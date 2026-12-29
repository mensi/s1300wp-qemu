/*
 * Realtek RTL930x (RTL9302D / Horaco ZX-SW82TS-L2P) QEMU machine model
 *
 * Designed for stock-vs-mainline U-Boot parity testing:
 *  - Cold boots unmodified stock LOADER (zx-sw82ts-l2p_v103.bin) from 0xbfc00000
 *  - Supports Phase 1 Stage-0 RAM chainload (loady -> go 0x81000000)
 *  - Supports Phase 2 cold-boot XIP -> SRAM -> PLL/DDR3 -> U-Boot SPL
 *  - Models Otto UART0 (both 32-bit <<24 stock and 8-bit mainline), SPI NOR
 *    controller + 32 MiB MX25L25645G flash, 64 KiB gated SRAM, Otto timers,
 *    GPIO + bit-banged I2C Hasivo STC8 15s watchdog (mcu@6f), SerDes indirect,
 *    PORT_ISO_CTRL isolation table, SMI C45 MDIO + dual RTL8224 quad-PHYs,
 *    and CPU-port 28 NIC DMA bridged to QEMU netdev (slirp TFTP).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bswap.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "qemu/units.h"
#include "hw/core/boards.h"
#include "hw/char/serial.h"
#include "hw/core/clock.h"
#include "hw/core/loader.h"
#include "hw/mips/mips.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/sysbus.h"
#include "net/net.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "system/system.h"
#include "cpu.h"

#define RTL930X_FLASH_SIZE      (32 * MiB)
#define RTL930X_XIP_SIZE        (4 * MiB)
#define RTL930X_SRAM_SIZE       (64 * KiB)
#define RTL930X_HIGHMEM_SIZE    (256 * MiB)

/* SPI controller registers (offset from 0x18001200) */
#define SFCR                    0x00
#define SFCR2                   0x04
#define SFCSR                   0x08
#define  SFCSR_CSB0             BIT(31)
#define  SFCSR_CSB1             BIT(30)
#define  SFCSR_LEN_SHIFT        28
#define  SFCSR_LEN_MASK         (3U << 28)
#define  SFCSR_RDY              BIT(27)
#define  SFCSR_IDLE             BIT(4)
#define SFDR                    0x0c

/* Switch core offsets (from 0x1b000000) */
#define SW_MODEL_NAME_INFO      0x0004
#define SW_CHIP_INFO            0x0008
#define SW_RST_GLB_CTRL_0       0x000c
#define SW_SDS_INDRT_ACCESS_0   0x03b0
#define SW_SDS_INDRT_ACCESS_1   0x03b4
#define SW_SDS_INDRT_ACCESS_2   0x03b8
#define SW_TBL_ACCESS_CTRL_0    0xb340
#define SW_TBL_ACCESS_DATA_0    0xb344
#define SW_SMI_GLB_CTRL         0xca00
#define SW_SMI_MAC_TYPE_CTRL    0xca04
#define SW_SMI_PORT0_15_SEL     0xca08
#define SW_SMI_PORT16_27_SEL    0xca0c
#define SW_SMI_POLL_CTRL        0xca90
#define SW_MAC_LINK_STS         0xcb10
#define SW_MAC_LINK_SPD_STS     0xcb18
#define SW_MAC_LINK_DUP_STS     0xcb28
#define SW_SMI_ACCESS_CTRL_0    0xcb70
#define SW_SMI_ACCESS_CTRL_1    0xcb74
#define SW_SMI_ACCESS_CTRL_2    0xcb78
#define SW_SMI_ACCESS_CTRL_3    0xcb7c
#define SW_SMI_PORT0_5_ADDR     0xcb80
#define SW_DMA_RX_BASE          0xdf00
#define SW_DMA_TX_BASE          0xe000
#define SW_DMA_IF_CTRL          0xe028
#define SW_PLL_CPU_CTRL0        0xe208
#define SW_PLL_CPU_MISC         0xe210
#define SW_PLL_SW_CTRL0         0xe214
#define SW_PLL_SW_DIV           0xe220

/* NIC descriptor bits */
#define NIC_OWN                 BIT(0)
#define NIC_WRAP                BIT(1)
#define NIC_DMA_TX_EN           BIT(5)
#define NIC_DMA_RX_EN           BIT(4)
#define NIC_DMA_TX0_FETCH       BIT(2)

/* RTL8224 simulated C45 PHY state */
typedef struct Rtl8224Phy {
    uint16_t sds_regs[64][32];
    uint16_t vnd1_sds_mode;
    uint16_t vnd1_sds_rdata;
    uint16_t vnd1_sds_wdata;
    uint16_t vnd1_pair_swap;
    uint16_t vnd1_pol_swap;
    uint16_t an_adv;
    uint16_t an_2g5;
    uint16_t vnd2_bmcr;
    uint16_t vnd2_ctrl1000;
    bool link_up;
} Rtl8224Phy;

/* Bit-banged I2C slave state for Hasivo STC8 MCU watchdog @ 0x6f */
typedef struct HasivoMcuI2c {
    int prev_scl;
    int prev_sda;
    int state;          /* 0=idle, 1=addr, 2=reg, 3=write, 4=read */
    int bit_cnt;
    uint8_t shift;
    bool ack_drive_low;
    bool selected;
    bool rw_read;
    uint8_t reg_ptr;
    bool unlocked;
    bool armed;
    QEMUTimer *wdt_timer;
} HasivoMcuI2c;

/* SPI NOR state machine */
typedef struct RtlSpiState {
    uint32_t sfcr;
    uint32_t sfcr2;
    uint32_t sfcsr;
    bool cs_active;
    bool addr4b;
    bool wren;
    uint8_t cmd;
    int cmd_bytes;
    uint32_t addr;
    int addr_bytes_needed;
    int dummy_bytes_needed;
    uint8_t tx_resp[8];
    int tx_resp_len;
    int tx_resp_pos;
    bool reading_flash;
    bool writing_flash;
} RtlSpiState;

typedef struct Rtl930xState {
    MIPSCPU *cpu;
    MemoryRegion sram;
    MemoryRegion highmem;
    MemoryRegion flash_mmio;
    MemoryRegion flash_xip;
    uint8_t *flash_buf;

    SerialState serial;
    MemoryRegion uart_mr;

    uint32_t soc_regs[0x6000 / 4];
    int64_t tc_start_ns[6];
    MemoryRegion soc_mr;

    RtlSpiState spi;
    MemoryRegion spi_mr;

    HasivoMcuI2c mcu;

    uint32_t sw_regs[0x10000 / 4];
    uint16_t sds_regs[12][64][32];
    uint32_t port_iso[29];
    Rtl8224Phy phys[32]; /* indexed by MDIO addr on bus 2 (1..8) */
    MemoryRegion sw_mr;

    NICState *nic;
    NICConf nic_conf;
    MemReentrancyGuard reentrancy_guard;
    uint32_t rx_ring_idx[32];
    uint32_t tx_ring_idx;
} Rtl930xState;

/* ---------- Hasivo STC8 MCU Watchdog (I2C 0x6f on GPIO3=SCL, GPIO4=SDA) ---------- */

static void hasivo_mcu_wdt_timeout(void *opaque)
{
    error_report("[rtl930x-qemu] Hasivo MCU watchdog (0x6f) expired (15s without keepalive) -> resetting!");
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void hasivo_mcu_rearm_timer(HasivoMcuI2c *m)
{
    if (m->armed) {
        timer_mod(m->wdt_timer, qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + 15000);
    } else {
        timer_del(m->wdt_timer);
    }
}

static uint8_t hasivo_mcu_read_reg(HasivoMcuI2c *m, uint8_t reg)
{
    if (reg == 0xfd) {
        return 0x91; /* Expected ID for Hasivo 0x6f MCU */
    }
    return 0x00;
}

static void hasivo_mcu_write_reg(HasivoMcuI2c *m, uint8_t reg, uint8_t val)
{
    if (reg == 0x09 && val == 0x4f) {
        m->unlocked = true;
    } else if (reg == 0x0a && m->unlocked) {
        m->unlocked = false;
        if (val == 0x4f) {
            m->armed = true;
            hasivo_mcu_rearm_timer(m);
        } else if (val == 0x3f) {
            m->armed = false;
            hasivo_mcu_rearm_timer(m);
        }
    } else if (reg == 0x0b && val == 0xee) {
        if (m->armed) {
            hasivo_mcu_rearm_timer(m);
        }
    }
}

static void hasivo_mcu_i2c_update(Rtl930xState *s)
{
    HasivoMcuI2c *m = &s->mcu;
    uint32_t dir = s->soc_regs[0x3308 / 4];
    uint32_t dat = s->soc_regs[0x330c / 4];
    int scl = (dir & BIT(3)) ? !!(dat & BIT(3)) : 1;
    int sda = (dir & BIT(4)) ? !!(dat & BIT(4)) : 1;

    /* START condition: SDA falling while SCL high */
    if (scl && m->prev_scl && m->prev_sda && !sda) {
        m->state = 1;
        m->bit_cnt = 0;
        m->shift = 0;
        m->ack_drive_low = false;
        m->selected = false;
    } else if (scl && m->prev_scl && !m->prev_sda && sda) {
        /* STOP condition: SDA rising while SCL high */
        m->state = 0;
        m->ack_drive_low = false;
        m->selected = false;
    } else if (!m->prev_scl && scl) {
        /* Rising edge of SCL: sample SDA or advance ACK */
        if (m->state == 1 || m->state == 2 || m->state == 3) {
            if (m->bit_cnt < 8) {
                m->shift = (m->shift << 1) | sda;
                m->bit_cnt++;
            } else {
                /* 9th clock (ACK) finished */
                m->bit_cnt = 0;
                if (m->state == 1) {
                    if ((m->shift >> 1) == 0x6f) {
                        m->selected = true;
                        m->rw_read = m->shift & 1;
                        if (m->rw_read) {
                            m->state = 4;
                            m->shift = hasivo_mcu_read_reg(m, m->reg_ptr);
                        } else {
                            m->state = 2;
                        }
                    } else {
                        m->state = 0;
                    }
                } else if (m->state == 2) {
                    m->reg_ptr = m->shift;
                    m->state = 3;
                } else if (m->state == 3) {
                    hasivo_mcu_write_reg(m, m->reg_ptr, m->shift);
                    m->reg_ptr++;
                }
                m->shift = (m->state == 4) ? hasivo_mcu_read_reg(m, m->reg_ptr) : 0;
            }
        } else if (m->state == 4) {
            if (m->bit_cnt < 8) {
                m->bit_cnt++;
            } else {
                /* Master ACK/NACK sampled on 9th clock */
                m->bit_cnt = 0;
                if (sda) {
                    m->state = 0; /* NACK -> done */
                } else {
                    m->reg_ptr++;
                    m->shift = hasivo_mcu_read_reg(m, m->reg_ptr);
                }
            }
        }
    } else if (m->prev_scl && !scl) {
        /* Falling edge of SCL: drive ACK or read bit */
        m->ack_drive_low = false;
        if ((m->state == 1 && m->bit_cnt == 8 && (m->shift >> 1) == 0x6f) ||
            ((m->state == 2 || m->state == 3) && m->bit_cnt == 8 && m->selected)) {
            m->ack_drive_low = true;
        } else if (m->state == 4 && m->bit_cnt < 8) {
            m->ack_drive_low = !((m->shift >> (7 - m->bit_cnt)) & 1);
        }
    }

    m->prev_scl = scl;
    m->prev_sda = sda;
}

/* ---------- UART0 Wrapper (supports 32-bit <<24 stock & 8-bit mainline) ---------- */

static uint64_t rtl930x_uart_read(void *opaque, hwaddr addr, unsigned size)
{
    Rtl930xState *s = opaque;
    uint32_t reg = (addr >> 2) & 7;
    uint32_t val = serial_io_ops.read(&s->serial, reg, 1) & 0xff;

    if (size == 4) {
        return (uint64_t)val << 24;
    }
    if ((addr & 3) == 0) {
        return val;
    }
    return 0;
}

static void rtl930x_uart_write(void *opaque, hwaddr addr, uint64_t val,
                               unsigned size)
{
    Rtl930xState *s = opaque;
    uint32_t reg = (addr >> 2) & 7;
    uint8_t byte;

    if (size == 4) {
        byte = (val >> 24) & 0xff;
    } else if ((addr & 3) == 0) {
        byte = val & 0xff;
    } else {
        return;
    }
    serial_io_ops.write(&s->serial, reg, byte, 1);
}

static const MemoryRegionOps rtl930x_uart_ops = {
    .read = rtl930x_uart_read,
    .write = rtl930x_uart_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* ---------- SPI NOR Controller (0x18001200) ---------- */

static void rtl_spi_process_tx_byte(Rtl930xState *s, uint8_t b)
{
    RtlSpiState *spi = &s->spi;

    if (spi->cmd_bytes == 0) {
        spi->cmd = b;
        spi->cmd_bytes = 1;
        spi->addr = 0;
        spi->addr_bytes_needed = 0;
        spi->dummy_bytes_needed = 0;
        spi->tx_resp_len = 0;
        spi->tx_resp_pos = 0;
        spi->reading_flash = false;
        spi->writing_flash = false;

        switch (b) {
        case 0x9f: /* RDID: MX25L25645G */
            spi->tx_resp[0] = 0xc2;
            spi->tx_resp[1] = 0x20;
            spi->tx_resp[2] = 0x19;
            spi->tx_resp_len = 3;
            break;
        case 0x05: /* RDSR */
            spi->tx_resp[0] = spi->wren ? 0x02 : 0x00;
            spi->tx_resp_len = 1;
            break;
        case 0x15: /* RDCR (Macronix config reg: bit 5 = 4B) */
            spi->tx_resp[0] = spi->addr4b ? 0x20 : 0x00;
            spi->tx_resp_len = 1;
            break;
        case 0x35: /* RDSR2 */
        case 0xc8: /* RDEAR */
            spi->tx_resp[0] = 0x00;
            spi->tx_resp_len = 1;
            break;
        case 0x06: /* WREN */
            spi->wren = true;
            break;
        case 0x04: /* WRDI */
            spi->wren = false;
            break;
        case 0xb7: /* EN4B */
            spi->addr4b = true;
            break;
        case 0xe9: /* EX4B */
            spi->addr4b = false;
            break;
        case 0x03: /* READ */
            spi->addr_bytes_needed = spi->addr4b ? 4 : 3;
            spi->reading_flash = true;
            break;
        case 0x0b: /* FAST_READ */
            spi->addr_bytes_needed = spi->addr4b ? 4 : 3;
            spi->dummy_bytes_needed = 1;
            spi->reading_flash = true;
            break;
        case 0x13: /* READ_4B */
            spi->addr_bytes_needed = 4;
            spi->reading_flash = true;
            break;
        case 0x0c: /* FAST_READ_4B */
            spi->addr_bytes_needed = 4;
            spi->dummy_bytes_needed = 1;
            spi->reading_flash = true;
            break;
        case 0x02: /* PP */
            spi->addr_bytes_needed = spi->addr4b ? 4 : 3;
            spi->writing_flash = true;
            break;
        case 0x12: /* PP_4B */
            spi->addr_bytes_needed = 4;
            spi->writing_flash = true;
            break;
        case 0x20: /* SE 4K */
        case 0xd8: /* BE 64K */
            spi->addr_bytes_needed = spi->addr4b ? 4 : 3;
            break;
        case 0x21: /* SE_4B 4K */
        case 0xdc: /* BE_4B 64K */
            spi->addr_bytes_needed = 4;
            break;
        default:
            break;
        }
        return;
    }

    if (spi->addr_bytes_needed > 0) {
        spi->addr = (spi->addr << 8) | b;
        spi->addr_bytes_needed--;
        if (spi->addr_bytes_needed == 0 && spi->wren) {
            if (spi->cmd == 0x20 || spi->cmd == 0x21) {
                uint32_t off = (spi->addr & ~(4096U - 1)) % RTL930X_FLASH_SIZE;
                memset(s->flash_buf + off, 0xff, 4096);
                spi->wren = false;
            } else if (spi->cmd == 0xd8 || spi->cmd == 0xdc) {
                uint32_t off = (spi->addr & ~(65536U - 1)) % RTL930X_FLASH_SIZE;
                memset(s->flash_buf + off, 0xff, 65536);
                spi->wren = false;
            }
        }
        return;
    }

    if (spi->dummy_bytes_needed > 0) {
        spi->dummy_bytes_needed--;
        return;
    }

    if (spi->writing_flash && spi->wren) {
        uint32_t off = spi->addr % RTL930X_FLASH_SIZE;
        s->flash_buf[off] &= b;
        spi->addr++;
    }
}

static uint8_t rtl_spi_pop_rx_byte(Rtl930xState *s)
{
    RtlSpiState *spi = &s->spi;

    if (!spi->cs_active) {
        return 0xff;
    }
    if (spi->tx_resp_pos < spi->tx_resp_len) {
        return spi->tx_resp[spi->tx_resp_pos++];
    }
    if (spi->reading_flash && spi->addr_bytes_needed == 0 &&
        spi->dummy_bytes_needed == 0) {
        uint8_t v = s->flash_buf[spi->addr % RTL930X_FLASH_SIZE];
        spi->addr++;
        return v;
    }
    return 0xff;
}

static uint64_t rtl930x_spi_read(void *opaque, hwaddr addr, unsigned size)
{
    Rtl930xState *s = opaque;
    RtlSpiState *spi = &s->spi;

    switch (addr) {
    case SFCR:
        return spi->sfcr;
    case SFCR2:
        return spi->sfcr2;
    case SFCSR: {
        uint32_t sts = ((spi->sfcsr & SFCSR_CSB0) ? BIT(11) : 0) |
                       ((spi->sfcsr & SFCSR_CSB1) ? BIT(10) : 0);
        return (spi->sfcsr & ~(BIT(11) | BIT(10))) | SFCSR_RDY | SFCSR_IDLE | sts;
    }
    case SFDR: {
        int n = ((spi->sfcsr & SFCSR_LEN_MASK) >> SFCSR_LEN_SHIFT) + 1;
        uint32_t v = 0;
        for (int i = 0; i < n; i++) {
            v |= (uint32_t)rtl_spi_pop_rx_byte(s) << (24 - 8 * i);
        }
        return v;
    }
    default:
        return 0;
    }
}

static void rtl930x_spi_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    Rtl930xState *s = opaque;
    RtlSpiState *spi = &s->spi;

    switch (addr) {
    case SFCR:
        spi->sfcr = val;
        break;
    case SFCR2:
        spi->sfcr2 = val;
        break;
    case SFCSR: {
        bool now_active = !(val & SFCSR_CSB0);
        spi->sfcsr = val;
        if (!now_active && spi->cs_active) {
            if (spi->writing_flash) {
                spi->wren = false;
            }
            spi->cmd_bytes = 0;
            spi->reading_flash = false;
            spi->writing_flash = false;
        } else if (now_active && !spi->cs_active) {
            spi->cmd_bytes = 0;
        }
        spi->cs_active = now_active;
        break;
    }
    case SFDR:
        if (spi->cs_active) {
            int n = ((spi->sfcsr & SFCSR_LEN_MASK) >> SFCSR_LEN_SHIFT) + 1;
            for (int i = 0; i < n; i++) {
                uint8_t b = (val >> (24 - 8 * i)) & 0xff;
                rtl_spi_process_tx_byte(s, b);
            }
        }
        break;
    default:
        break;
    }
}

static const MemoryRegionOps rtl930x_spi_ops = {
    .read = rtl930x_spi_read,
    .write = rtl930x_spi_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* ---------- SoC System Registers (0x18000000..0x18005fff) ---------- */

static uint64_t rtl930x_soc_read(void *opaque, hwaddr addr, unsigned size)
{
    Rtl930xState *s = opaque;
    uint32_t off = addr & ~3U;

    if (off >= sizeof(s->soc_regs)) {
        return 0;
    }

    /* Otto timers TC0..TC5: 0x3200 + n * 0x10 (DATA=+0, CNT=+4, CTRL=+8) */
    if (off >= 0x3200 && off < 0x3260) {
        int tc = (off - 0x3200) / 0x10;
        int reg = (off - 0x3200) % 0x10;
        if (reg == 4) {
            uint32_t ctrl = s->soc_regs[(0x3200 + tc * 0x10 + 8) / 4];
            if (ctrl & BIT(28)) {
                uint32_t div = ctrl & 0xffff;
                if (!div) {
                    div = 1;
                }
                int64_t elapsed_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) -
                                     s->tc_start_ns[tc];
                if (elapsed_ns < 0) {
                    elapsed_ns = 0;
                }
                /* LX clock = 175 MHz */
                uint64_t ticks = (uint64_t)elapsed_ns * 175ULL / (1000ULL * div);
                return ticks & 0x0fffffffU;
            }
        }
    }

    /* GPIO DATA register reflects bit-banged I2C slave SDA pull-down */
    if (off == 0x330c) {
        uint32_t dir = s->soc_regs[0x3308 / 4];
        uint32_t dat = s->soc_regs[0x330c / 4];
        /* Input pins default high (external pull-ups on SCL/SDA) */
        if (!(dir & BIT(3))) {
            dat |= BIT(3);
        }
        if (!(dir & BIT(4))) {
            if (s->mcu.ack_drive_low) {
                dat &= ~BIT(4);
            } else {
                dat |= BIT(4);
            }
        }
        return dat;
    }

    return s->soc_regs[off / 4];
}

static void rtl930x_soc_write(void *opaque, hwaddr addr, uint64_t val,
                              unsigned size)
{
    Rtl930xState *s = opaque;
    uint32_t off = addr & ~3U;

    if (off >= sizeof(s->soc_regs)) {
        return;
    }

    /* DMCR / D3ZQCCR / ZQ auto-cal / DACCR / DACSPCR: clear busy bit 31 */
    if (off == 0x101c || off == 0x1080 || off == 0x1094 ||
        off == 0x1500 || off == 0x1504) {
        val &= ~BIT(31);
    }
    if (off == 0x1094) {
        s->soc_regs[0x1098 / 4] = 0x2108e101;
    }
    /* MSRR: clear DRAM_CMD_GOING / FLUSH_OCP_CMD immediately */
    if (off == 0x1038) {
        val &= ~(BIT(31) | BIT(30));
    }

    s->soc_regs[off / 4] = val;

    /* SRAM mapping control: SRAMSAR0 (0x4000) or UMSAR0 (0x1300) */
    if (off == 0x4000 || off == 0x1300) {
        bool en = (s->soc_regs[0x4000 / 4] & 1) || (s->soc_regs[0x1300 / 4] & 1);
        memory_region_set_enabled(&s->sram, en);
    }

    /* Otto timer enable timestamp */
    if (off >= 0x3200 && off < 0x3260) {
        int tc = (off - 0x3200) / 0x10;
        int reg = (off - 0x3200) % 0x10;
        if (reg == 8 && (val & BIT(28))) {
            s->tc_start_ns[tc] = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
    }

    /* GPIO DIR/DATA update -> clock Hasivo MCU I2C slave */
    if (off == 0x3308 || off == 0x330c) {
        hasivo_mcu_i2c_update(s);
    }
}

static const MemoryRegionOps rtl930x_soc_ops = {
    .read = rtl930x_soc_read,
    .write = rtl930x_soc_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 4,
};

/* ---------- RTL8224 Clause-45 PHY Simulation ---------- */

static uint16_t rtl8224_c45_read(Rtl930xState *s, int phy_addr,
                                 int devad, int reg)
{
    if (phy_addr < 1 || phy_addr > 8) {
        return 0xffff;
    }
    Rtl8224Phy *p = &s->phys[phy_addr];

    if (devad == 1) { /* PMAPMD */
        if (reg == 2 || reg == 14) {
            return 0x001c;
        }
        if (reg == 3 || reg == 15) {
            return 0xcad0;
        }
        if (reg == 1) { /* STAT1 */
            return p->link_up ? 0x0004 : 0x0000;
        }
        if (reg == 8) { /* STAT2: device present */
            return 0x8000;
        }
        if (reg == 5) { /* DEVS1 */
            return BIT(1) | BIT(7);
        }
        if (reg == 6) { /* DEVS2 */
            return BIT(14) | BIT(15); /* VEND1 + VEND2 */
        }
        return 0;
    }
    if (devad == 7) { /* AN */
        if (reg == 0) {
            return 0x1000; /* AN enabled */
        }
        if (reg == 1) {
            return p->link_up ? 0x002c : 0x0008; /* AN complete + link */
        }
        if (reg == 16) {
            return p->an_adv;
        }
        if (reg == 32) {
            return p->an_2g5;
        }
        if (reg == 33) {
            return p->link_up ? 0x0020 : 0x0000; /* LP 2.5G capable */
        }
        return 0;
    }
    if (devad == 30) { /* VEND1 */
        switch (reg) {
        case 0x7b20: /* RTL8224_VND1_SERDES_MODE */
            return p->vnd1_sds_mode;
        case 0x03f8: /* RTL8224_VND1_SERDES_CMD */
            return 0x0000; /* SerDes CMD not busy */
        case 0x03fc: /* RTL8224_VND1_SERDES_READ */
            return p->vnd1_sds_rdata;
        case 0x0400: /* RTL8224_VND1_SERDES_WRITE */
            return p->vnd1_sds_wdata;
        case 0x0a90: /* RTL8224_VND1_MDI_PAIR_SWAP */
            return p->vnd1_pair_swap;
        case 0x0a94: /* RTL8224_VND1_MDI_POLARITY_SWAP */
            return p->vnd1_pol_swap;
        default:
            return 0;
        }
    }
    if (devad == 31) { /* VEND2: C22 mapped at 0xa400 + 2*reg */
        if (reg == 0xa400) { /* BMCR */
            return p->vnd2_bmcr & ~0x8200; /* clear reset & restart AN */
        }
        if (reg == 0xa402) { /* BMSR */
            return p->link_up ? 0x796d : 0x7949;
        }
        if (reg == 0xa404) {
            return 0x001c;
        }
        if (reg == 0xa406) {
            return 0xcad0;
        }
        if (reg == 0xa412) { /* CTRL1000 */
            return p->vnd2_ctrl1000;
        }
        if (reg == 0xa414) { /* STAT1000 */
            return p->link_up ? 0x3800 : 0x0000;
        }
        if (reg == 0xa434) { /* RTL8211F/822x PHYSR: 2500 Full Link Up */
            /* bit 2 = link, bit 3 = duplex, speed mask 0x0230 = 0x0210 -> 2500M */
            return p->link_up ? 0x021c : 0x0000;
        }
        return 0;
    }
    return 0;
}

static void rtl8224_c45_write(Rtl930xState *s, int phy_addr,
                              int devad, int reg, uint16_t val)
{
    if (phy_addr < 1 || phy_addr > 8) {
        return;
    }
    Rtl8224Phy *p = &s->phys[phy_addr];

    if (devad == 7) {
        if (reg == 16) {
            p->an_adv = val;
        } else if (reg == 32) {
            p->an_2g5 = val;
        }
    } else if (devad == 30) {
        switch (reg) {
        case 0x7b20: /* RTL8224_VND1_SERDES_MODE */
            p->vnd1_sds_mode = val;
            break;
        case 0x0400: /* RTL8224_VND1_SERDES_WRITE */
            p->vnd1_sds_wdata = val;
            break;
        case 0x03f8: { /* RTL8224_VND1_SERDES_CMD */
            int sds_page = (val >> 1) & 0x3f;
            int sds_reg = (val >> 7) & 0x1f;
            bool is_write = (val & BIT(14)) != 0;
            if (is_write) {
                p->sds_regs[sds_page][sds_reg] = p->vnd1_sds_wdata;
            } else {
                p->vnd1_sds_rdata = p->sds_regs[sds_page][sds_reg];
            }
            break;
        }
        case 0x0a90: /* RTL8224_VND1_MDI_PAIR_SWAP */
            p->vnd1_pair_swap = val;
            break;
        case 0x0a94: /* RTL8224_VND1_MDI_POLARITY_SWAP */
            p->vnd1_pol_swap = val;
            break;
        default:
            break;
        }
    } else if (devad == 31) {
        if (reg == 0xa400) {
            p->vnd2_bmcr = val;
        } else if (reg == 0xa412) {
            p->vnd2_ctrl1000 = val;
        }
    }
}

/* ---------- CPU-Port 28 NIC DMA ---------- */

static void rtl930x_nic_do_tx(Rtl930xState *s)
{
    uint32_t ring_base = s->sw_regs[SW_DMA_TX_BASE / 4];

    if (!ring_base || !(s->sw_regs[SW_DMA_IF_CTRL / 4] & NIC_DMA_TX_EN)) {
        return;
    }

    for (int limit = 0; limit < 16; limit++) {
        uint32_t entry_addr = ring_base + s->tx_ring_idx * 4;
        uint32_t entry;
        address_space_read(&address_space_memory, entry_addr,
                           MEMTXATTRS_UNSPECIFIED, &entry, 4);
        entry = be32_to_cpu(entry);

        if (!(entry & NIC_OWN)) {
            break;
        }

        uint32_t hdr_addr = entry & ~3U;
        uint8_t hdr[32];
        address_space_read(&address_space_memory, hdr_addr,
                           MEMTXATTRS_UNSPECIFIED, hdr, 32);

        uint32_t buf_addr = ldl_be_p(hdr + 0);
        uint16_t len = lduw_be_p(hdr + 10);
        uint16_t dpm_hi = lduw_be_p(hdr + 24); /* tag[6] */
        uint16_t dpm_lo = lduw_be_p(hdr + 26); /* tag[7] */
        uint32_t dpm = ((uint32_t)dpm_hi << 16) | dpm_lo;

        if (len > 4 && len <= 2048 && s->nic && (dpm & BIT(16))) {
            uint8_t pkt[2048];
            uint16_t wire_len = len - 4; /* strip 4-byte empty FCS */
            address_space_read(&address_space_memory, buf_addr,
                               MEMTXATTRS_UNSPECIFIED, pkt, wire_len);
            qemu_send_packet(qemu_get_queue(s->nic), pkt, wire_len);
        }

        entry &= ~NIC_OWN;
        uint32_t entry_be = cpu_to_be32(entry);
        address_space_write(&address_space_memory, entry_addr,
                            MEMTXATTRS_UNSPECIFIED, &entry_be, 4);

        if (entry & NIC_WRAP) {
            s->tx_ring_idx = 0;
        } else {
            s->tx_ring_idx++;
        }
    }
}

static ssize_t rtl930x_eth_receive(NetClientState *nc, const uint8_t *buf,
                                   size_t size)
{
    Rtl930xState *s = qemu_get_nic_opaque(nc);
    uint32_t ring_base = s->sw_regs[SW_DMA_RX_BASE / 4];

    if (!ring_base || !(s->sw_regs[SW_DMA_IF_CTRL / 4] & NIC_DMA_RX_EN)) {
        return size;
    }
    if (!(s->port_iso[16] & BIT(28))) {
        return size; /* lan1 isolated from CPU */
    }
    if (size + 4 > 1664) {
        return size;
    }

    uint32_t entry_addr = ring_base + s->rx_ring_idx[0] * 4;
    uint32_t entry;
    address_space_read(&address_space_memory, entry_addr,
                       MEMTXATTRS_UNSPECIFIED, &entry, 4);
    entry = be32_to_cpu(entry);

    if (!(entry & NIC_OWN)) {
        return 0; /* ring full */
    }

    uint32_t hdr_addr = entry & ~3U;
    uint8_t hdr[32];
    address_space_read(&address_space_memory, hdr_addr,
                       MEMTXATTRS_UNSPECIFIED, hdr, 32);

    uint32_t buf_addr = ldl_be_p(hdr + 0);
    uint8_t fcs[4] = { 0, 0, 0, 0 };
    address_space_write(&address_space_memory, buf_addr,
                        MEMTXATTRS_UNSPECIFIED, buf, size);
    address_space_write(&address_space_memory, buf_addr + size,
                        MEMTXATTRS_UNSPECIFIED, fcs, 4);

    stw_be_p(hdr + 8, 0); /* off_more */
    stw_be_p(hdr + 10, (uint16_t)(size + 4)); /* len with FCS */
    memset(hdr + 12, 0, 20);
    stw_be_p(hdr + 12, (uint16_t)(16 << 8)); /* tag[0]: rx port = 16 (lan1) */
    address_space_write(&address_space_memory, hdr_addr,
                        MEMTXATTRS_UNSPECIFIED, hdr, 32);

    entry &= ~NIC_OWN;
    uint32_t entry_be = cpu_to_be32(entry);
    address_space_write(&address_space_memory, entry_addr,
                        MEMTXATTRS_UNSPECIFIED, &entry_be, 4);

    if (entry & NIC_WRAP) {
        s->rx_ring_idx[0] = 0;
    } else {
        s->rx_ring_idx[0]++;
    }

    return size;
}

static NetClientInfo rtl930x_net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .receive = rtl930x_eth_receive,
};

/* ---------- Switch Core MMIO (0x1b000000..0x1b00ffff) ---------- */

static int rtl930x_smi_port_to_addr(Rtl930xState *s, int pn, int *bus_out)
{
    uint32_t sel_reg = (pn < 16) ? s->sw_regs[SW_SMI_PORT0_15_SEL / 4]
                                 : s->sw_regs[SW_SMI_PORT16_27_SEL / 4];
    int bus = (sel_reg >> ((pn % 16) * 2)) & 3;
    uint32_t addr_reg = s->sw_regs[(SW_SMI_PORT0_5_ADDR + (pn / 6) * 4) / 4];
    int phy_addr = (addr_reg >> ((pn % 6) * 5)) & 0x1f;
    if (bus_out) {
        *bus_out = bus;
    }
    return phy_addr;
}

static uint64_t rtl930x_sw_read(void *opaque, hwaddr addr, unsigned size)
{
    Rtl930xState *s = opaque;
    uint32_t off = addr & ~3U;

    if (off >= sizeof(s->sw_regs)) {
        return 0;
    }

    if (off == 0xe200) {
        /* PLL_GLB_CTRL: always report PLL ready/locked bits 15:12 */
        return s->sw_regs[off / 4] | 0x0000f000U;
    }

    if (off == SW_MAC_LINK_STS) {
        /* Report lan1 (port 16) and CPU port 28 link up */
        return BIT(16) | BIT(28);
    }
    if (off == SW_MAC_LINK_DUP_STS) {
        return BIT(16) | BIT(28);
    }
    if (off == SW_MAC_LINK_SPD_STS + 8) {
        /* Ports 16..23: 4 bits each; port 16 = 5 (2500M) */
        return 5U;
    }

    return s->sw_regs[off / 4];
}

static void rtl930x_sw_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned size)
{
    Rtl930xState *s = opaque;
    uint32_t off = addr & ~3U;

    if (off >= sizeof(s->sw_regs)) {
        return;
    }

    if (off == SW_CHIP_INFO) {
        s->sw_regs[off / 4] = (val & 0xa0000) ? 0x10000000 : 0;
        return;
    }

    if (off == SW_RST_GLB_CTRL_0) {
        if (val & BIT(0)) {
            qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
            return;
        }
        if (val & (BIT(1) | BIT(2))) {
            /* NIC / queue reset self-clears and resets ring indices */
            memset(s->rx_ring_idx, 0, sizeof(s->rx_ring_idx));
            s->tx_ring_idx = 0;
        }
        s->sw_regs[off / 4] = val & ~(BIT(1) | BIT(2));
        return;
    }

    /* SerDes indirect access: 0x03b0 = cmd, 0x03b4 = data */
    if (off == SW_SDS_INDRT_ACCESS_0) {
        int sds_id = (val >> 2) & 0x1f;
        int page = (val >> 7) & 0x3f;
        int reg = (val >> 13) & 0x1f;
        bool is_write = (val & BIT(1)) != 0;

        if (sds_id < 12 && page < 64 && reg < 32) {
            if (is_write) {
                s->sds_regs[sds_id][page][reg] =
                    s->sw_regs[SW_SDS_INDRT_ACCESS_1 / 4] & 0xffff;
            } else {
                uint16_t rv = s->sds_regs[sds_id][page][reg];
                if (page == 0x1f && reg == 0x14) {
                    /* WDIG_REG20: clock ready even+odd lanes, RX not idle */
                    rv |= 0x0030;
                } else if (page == 0x05 && reg == 0x00) {
                    /* TGR_STD_1_REG00: 10GBASE-R / USXGMII RX link up */
                    rv |= BIT(12);
                }
                s->sw_regs[SW_SDS_INDRT_ACCESS_1 / 4] = rv;
            }
        }
        s->sw_regs[off / 4] = val & ~BIT(0); /* clear busy */
        return;
    }

    /* Table access engine (PORT_ISO_CTRL = table 6) */
    if (off == SW_TBL_ACCESS_CTRL_0) {
        int tbl = (val >> 12) & 0xf;
        int idx = val & 0xfff;
        bool is_write = (val & BIT(16)) != 0;

        if (tbl == 6 && idx < 29) {
            if (is_write) {
                uint32_t mask = s->sw_regs[SW_TBL_ACCESS_DATA_0 / 4] >> 3;
                if (idx < 28 && (mask & 0x0fffffffU)) {
                    error_report("[rtl930x-qemu] WARNING: PORT_ISO_CTRL[%d] enables front-panel forwarding mask 0x%08x!",
                                 idx, mask);
                }
                s->port_iso[idx] = mask;
            } else {
                s->sw_regs[SW_TBL_ACCESS_DATA_0 / 4] = s->port_iso[idx] << 3;
            }
        }
        s->sw_regs[off / 4] = val & ~BIT(17); /* clear EXEC */
        return;
    }

    /* SMI / MDIO indirect access */
    if (off == SW_SMI_ACCESS_CTRL_1 && (val & BIT(0))) {
        uint32_t port_mask = s->sw_regs[SW_SMI_ACCESS_CTRL_0 / 4];
        bool is_c45 = (val & BIT(1)) != 0;
        bool is_write = (val & BIT(2)) != 0;
        uint32_t c45 = s->sw_regs[SW_SMI_ACCESS_CTRL_3 / 4];
        int devad = (c45 >> 16) & 0x1f;
        int reg = c45 & 0xffff;
        uint16_t io_hi = (s->sw_regs[SW_SMI_ACCESS_CTRL_2 / 4] >> 16) & 0xffff;
        uint16_t rdata = 0xffff;
        bool fail = true;

        if (!is_write) {
            /* RTL930x read: port number is in CTRL_2[31:16] */
            int pn = io_hi & 0x1f;
            if (pn < 28) {
                int bus = 0;
                int phy_addr = rtl930x_smi_port_to_addr(s, pn, &bus);
                if (bus == 2 && is_c45 && phy_addr >= 1 && phy_addr <= 8) {
                    fail = false;
                    rdata = rtl8224_c45_read(s, phy_addr, devad, reg);
                }
            }
        } else {
            /* RTL930x write: port mask is in CTRL_0, write data in CTRL_2[31:16] */
            for (int pn = 0; pn < 28; pn++) {
                if (!(port_mask & BIT(pn))) {
                    continue;
                }
                int bus = 0;
                int phy_addr = rtl930x_smi_port_to_addr(s, pn, &bus);
                if (bus == 2 && is_c45 && phy_addr >= 1 && phy_addr <= 8) {
                    fail = false;
                    rtl8224_c45_write(s, phy_addr, devad, reg, io_hi);
                }
            }
        }

        if (!is_write) {
            s->sw_regs[SW_SMI_ACCESS_CTRL_2 / 4] =
                (s->sw_regs[SW_SMI_ACCESS_CTRL_2 / 4] & 0xffff0000U) | rdata;
        }
        uint32_t res = val & ~(BIT(0) | BIT(25));
        if (fail) {
            res |= BIT(25); /* CMD_FAIL */
        }
        s->sw_regs[off / 4] = res;
        return;
    }

    s->sw_regs[off / 4] = val;

    if (off == SW_DMA_RX_BASE) {
        s->rx_ring_idx[0] = 0;
    } else if (off == SW_DMA_TX_BASE) {
        s->tx_ring_idx = 0;
    } else if (off == SW_DMA_IF_CTRL) {
        if (val & NIC_DMA_TX0_FETCH) {
            rtl930x_nic_do_tx(s);
            s->sw_regs[off / 4] &= ~NIC_DMA_TX0_FETCH;
        }
    }
}

static const MemoryRegionOps rtl930x_sw_ops = {
    .read = rtl930x_sw_read,
    .write = rtl930x_sw_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

/* ---------- Reset & Machine Init ---------- */

static void rtl930x_reset(void *opaque)
{
    Rtl930xState *s = opaque;

    cpu_reset(CPU(s->cpu));
    s->cpu->env.active_tc.PC = (target_long)(int32_t)0xbfc00000;

    memset(s->soc_regs, 0, sizeof(s->soc_regs));
    s->soc_regs[0x0044 / 4] = 0x00000004; /* SOC_SSR: PLL active */
    s->soc_regs[0x0228 / 4] = 0x00000303; /* LPSR */
    s->soc_regs[0x022c / 4] = 0x00000001; /* DCER */
    s->soc_regs[0x023c / 4] = 0x26a33860; /* MEM_PLL2 */
    s->soc_regs[0x0240 / 4] = 0x2e0f0000; /* MEM_PLL3: 600 MHz DDR */
    s->soc_regs[0x0244 / 4] = 0x00000fff; /* MEM_PLL4 */
    s->soc_regs[0x1000 / 4] = 0x20241e60; /* MCR: DDR3 */
    s->soc_regs[0x1004 / 4] = 0x21421003; /* DCR: 512 MiB x16 */
    s->soc_regs[0x1008 / 4] = 0x99644838; /* DTR0 */
    s->soc_regs[0x100c / 4] = 0x0808061f; /* DTR1 */
    s->soc_regs[0x1010 / 4] = 0x0a116000; /* DTR2 */
    s->soc_regs[0x101c / 4] = 0x00130000; /* DMCR */
    s->soc_regs[0x40f8 / 4] = 0x00000085; /* CPU_SRAM_ASY_TIMING */

    memory_region_set_enabled(&s->sram, false);

    memset(&s->spi, 0, sizeof(s->spi));
    s->spi.sfcr = 0x5fc00244;
    s->spi.sfcr2 = 0x03e00000;
    s->spi.sfcsr = SFCSR_CSB0 | SFCSR_CSB1 | SFCSR_RDY | SFCSR_IDLE;

    s->mcu.prev_scl = 1;
    s->mcu.prev_sda = 1;
    s->mcu.state = 0;
    s->mcu.ack_drive_low = false;
    s->mcu.selected = false;
    s->mcu.unlocked = false;
    s->mcu.armed = false;
    timer_del(s->mcu.wdt_timer);

    memset(s->sw_regs, 0, sizeof(s->sw_regs));
    s->sw_regs[SW_MODEL_NAME_INFO / 4] = 0x93022001;
    s->sw_regs[SW_PLL_CPU_CTRL0 / 4] = 0x000003e0; /* VCO 3200 MHz */
    s->sw_regs[SW_PLL_CPU_MISC / 4] = 0x00000020;  /* CPU 800 MHz */
    s->sw_regs[SW_PLL_SW_CTRL0 / 4] = 0x000002f0;  /* SW VCO 2450 MHz */
    s->sw_regs[SW_PLL_SW_DIV / 4] = 0x0000ca00;    /* LX 175 MHz, NOR 153.125 MHz */

    memset(s->port_iso, 0, sizeof(s->port_iso));
    memset(s->rx_ring_idx, 0, sizeof(s->rx_ring_idx));
    s->tx_ring_idx = 0;

    memset(s->phys, 0, sizeof(s->phys));
    for (int i = 1; i <= 8; i++) {
        s->phys[i].vnd2_bmcr = 0x1140;
        s->phys[i].an_adv = 0x0de1;
        s->phys[i].an_2g5 = 0x0080;
        s->phys[i].vnd2_ctrl1000 = 0x0200;
    }
    s->phys[1].link_up = true; /* lan1 connected to host TFTP server */
}

static void mips_rtl930x_init(MachineState *machine)
{
    Rtl930xState *s = g_new0(Rtl930xState, 1);
    MemoryRegion *sysmem = get_system_memory();
    Clock *cpuclk;

    cpuclk = clock_new(OBJECT(machine), "cpu-refclk");
    clock_set_hz(cpuclk, 800000000ULL);

    s->cpu = mips_cpu_create_with_clock(machine->cpu_type, cpuclk,
                                        TARGET_BIG_ENDIAN);
    cpu_mips_irq_init_cpu(s->cpu);
    cpu_mips_clock_init(s->cpu);

    /* Lowmem DRAM (256 MiB at 0x00000000) */
    memory_region_add_subregion(sysmem, 0x00000000, machine->ram);

    /* Highmem DRAM (256 MiB at 0x20000000) */
    memory_region_init_ram(&s->highmem, NULL, "rtl930x.highmem",
                           RTL930X_HIGHMEM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, 0x20000000, &s->highmem);

    /* 64 KiB on-chip SRAM at 0x1f000000 (gated by SRAMSAR0/UMSAR0) */
    memory_region_init_ram(&s->sram, NULL, "rtl930x.sram",
                           RTL930X_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(sysmem, 0x1f000000, &s->sram);

    /* 32 MiB SPI NOR flash mapped at 0x14000000 and 4 MiB XIP at 0x1fc00000 */
    memory_region_init_ram(&s->flash_mmio, NULL, "rtl930x.flash",
                           RTL930X_FLASH_SIZE, &error_fatal);
    s->flash_buf = memory_region_get_ram_ptr(&s->flash_mmio);
    memset(s->flash_buf, 0xff, RTL930X_FLASH_SIZE);

    if (machine->firmware) {
        ssize_t sz = load_image_size(machine->firmware, s->flash_buf,
                                     RTL930X_FLASH_SIZE);
        if (sz < 0) {
            error_report("Could not load flash image '%s'", machine->firmware);
            exit(1);
        }
    }

    memory_region_set_readonly(&s->flash_mmio, true);
    memory_region_add_subregion(sysmem, 0x14000000, &s->flash_mmio);

    memory_region_init_alias(&s->flash_xip, NULL, "rtl930x.xip",
                             &s->flash_mmio, 0, RTL930X_XIP_SIZE);
    memory_region_add_subregion(sysmem, 0x1fc00000, &s->flash_xip);

    /* SoC registers (0x18000000..0x18005fff) */
    memory_region_init_io(&s->soc_mr, NULL, &rtl930x_soc_ops, s,
                          "rtl930x.soc", 0x6000);
    memory_region_add_subregion(sysmem, 0x18000000, &s->soc_mr);

    /* SPI controller overlay at 0x18001200 */
    memory_region_init_io(&s->spi_mr, NULL, &rtl930x_spi_ops, s,
                          "rtl930x.spi", 0x100);
    memory_region_add_subregion_overlap(sysmem, 0x18001200, &s->spi_mr, 1);

    /* UART0 overlay at 0x18002000 */
    object_initialize_child(OBJECT(machine), "serial", &s->serial, TYPE_SERIAL);
    qdev_prop_set_uint32(DEVICE(&s->serial), "baudbase", 175000000 / 16);
    if (serial_hd(0)) {
        qdev_prop_set_chr(DEVICE(&s->serial), "chardev", serial_hd(0));
    }
    qdev_realize(DEVICE(&s->serial), NULL, &error_fatal);
    s->serial.irq = s->cpu->env.irq[2];

    memory_region_init_io(&s->uart_mr, NULL, &rtl930x_uart_ops, s,
                          "rtl930x.uart0", 0x100);
    memory_region_add_subregion_overlap(sysmem, 0x18002000, &s->uart_mr, 1);

    /* Switch core registers (0x1b000000..0x1b00ffff) */
    memory_region_init_io(&s->sw_mr, NULL, &rtl930x_sw_ops, s,
                          "rtl930x.swcore", 0x10000);
    memory_region_add_subregion(sysmem, 0x1b000000, &s->sw_mr);

    /* Hasivo MCU watchdog timer */
    s->mcu.wdt_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                    hasivo_mcu_wdt_timeout, s);

    /* Optional QEMU NIC wired to CPU port 28 <-> lan1 (port 16) */
    {
        NICInfo *nd = qemu_find_nic_info("rtl930x-eth", true, NULL);
        if (nd) {
            nd->instantiated = 1;
            s->nic_conf.macaddr = nd->macaddr;
            s->nic_conf.peers.ncs[0] = nd->netdev;
            s->nic = qemu_new_nic(&rtl930x_net_info, &s->nic_conf,
                                  "rtl930x-eth", "rtl930x-eth",
                                  &s->reentrancy_guard, s);
        }
    }

    qemu_register_reset(rtl930x_reset, s);
}

static void mips_rtl930x_machine_init(MachineClass *mc)
{
    mc->desc = "Realtek RTL930x / Horaco ZX-SW82TS-L2P Switch SoC";
    mc->init = mips_rtl930x_init;
    mc->default_cpu_type = MIPS_CPU_TYPE_NAME("34Kf");
    mc->default_ram_size = 256 * MiB;
    mc->default_ram_id = "rtl930x.ram";
    mc->default_nic = "rtl930x-eth";
}

DEFINE_MACHINE("rtl930x", mips_rtl930x_machine_init)
