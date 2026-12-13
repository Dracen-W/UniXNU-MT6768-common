/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * mt6768_i2c.c - OS-agnostic MT6768 I2C v2 PIO/FIFO controller driver.
 *
 * Uses the controller's built-in 8-byte FIFO in polling mode so callers
 * need neither APDMA descriptors nor IRQ wiring for short register transfers
 * (panel backlight ICs, battery fuel gauges, bias regulators, sensors).
 */
#include "mt6768_i2c/mt6768_i2c.h"

#define MT6768_I2C_DEFAULT_TIMEOUT_US  20000U
#define MT6768_I2C_POLL_STEP_US        10U

/* Safe ~100 kHz fallback timing when bootloader left TIMING uninitialized. */
#define MT6768_I2C_FALLBACK_TIMING     0x0528U
#define MT6768_I2C_FALLBACK_LTIMING    0x0528U
#define MT6768_I2C_FALLBACK_HS         0x0102U
#define MT6768_I2C_FALLBACK_CLK_DIV    0x0000U
#define MT6768_I2C_FALLBACK_EXT_CONF   0x8001U
#define MT6768_I2C_FALLBACK_SDA_TIMING 0x0000U

static inline uint32_t i2c_rd(const mt6768_i2c_t *bus, uint32_t off) {
    return bus->ops.read_i2c(bus->ops.ctx, off);
}

static inline void i2c_wr(const mt6768_i2c_t *bus, uint32_t off, uint32_t val) {
    bus->ops.write_i2c(bus->ops.ctx, off, val);
}

static inline void i2c_udelay(const mt6768_i2c_t *bus, uint32_t us) {
    if (bus->ops.udelay) {
        bus->ops.udelay(bus->ops.ctx, us);
    }
}

static void i2c_apply_timing(const mt6768_i2c_t *bus) {
    i2c_wr(bus, MT6768_I2C_REG_IO_CONFIG, bus->timing.io_config);
    i2c_wr(bus, MT6768_I2C_REG_CLOCK_DIV, bus->timing.clock_div);
    i2c_wr(bus, MT6768_I2C_REG_SCL_MIS_COMP, 0U);
    i2c_wr(bus, MT6768_I2C_REG_SDA_TIMING, bus->timing.sda_timing);
    i2c_wr(bus, MT6768_I2C_REG_TIMING, bus->timing.timing);
    i2c_wr(bus, MT6768_I2C_REG_LTIMING, bus->timing.ltiming);
    i2c_wr(bus, MT6768_I2C_REG_HS, bus->timing.hs);
    i2c_wr(bus, MT6768_I2C_REG_EXT_CONF, bus->timing.ext_conf);
    i2c_wr(bus, MT6768_I2C_REG_DELAY_LEN, MT6768_I2C_DELAY_LEN_DEFAULT);
}

void mt6768_i2c_reset(mt6768_i2c_t *bus) {
    if (!bus || !bus->ops.read_i2c || !bus->ops.write_i2c) {
        return;
    }

    i2c_wr(bus, MT6768_I2C_REG_START, 0U);
    i2c_wr(bus, MT6768_I2C_REG_INTR_MASK, 0U);
    i2c_wr(bus, MT6768_I2C_REG_INTR_STAT, MT6768_I2C_INTR_ALL);
    i2c_wr(bus, MT6768_I2C_REG_SOFTRESET, MT6768_I2C_SOFTRESET_EN);
    i2c_udelay(bus, 10U);
    i2c_wr(bus, MT6768_I2C_REG_SOFTRESET, 0U);
    i2c_wr(bus, MT6768_I2C_REG_FIFO_ADDR_CLR, MT6768_I2C_FIFO_CLR_EN);
    i2c_wr(bus, MT6768_I2C_REG_INTR_STAT, MT6768_I2C_INTR_ALL);
    i2c_apply_timing(bus);
}

int mt6768_i2c_init(mt6768_i2c_t *bus, const mt6768_i2c_ops_t *ops, bool open_drain) {
    uint32_t hw_timing;

    if (!bus || !ops || !ops->read_i2c || !ops->write_i2c) {
        return MT6768_I2C_ERR_ARG;
    }

    bus->ops = *ops;
    bus->timeout_us = MT6768_I2C_DEFAULT_TIMEOUT_US;
    bus->open_drain = open_drain;

    if (bus->ops.write_infra) {
        bus->ops.write_infra(bus->ops.ctx, MT6768_INFRA_CG0_CLR,
                             MT6768_INFRA_CG0_I2C_AP_BIT);
    }

    /* Preserve bootloader-calibrated bus timing if already configured. */
    hw_timing = i2c_rd(bus, MT6768_I2C_REG_TIMING) & 0xFFFFU;
    if (hw_timing != 0U) {
        bus->timing.timing = hw_timing;
        bus->timing.ltiming = i2c_rd(bus, MT6768_I2C_REG_LTIMING) & 0xFFFFU;
        bus->timing.hs = i2c_rd(bus, MT6768_I2C_REG_HS) & 0xFFFFU;
        bus->timing.clock_div = i2c_rd(bus, MT6768_I2C_REG_CLOCK_DIV) & 0xFFFFU;
        bus->timing.ext_conf = i2c_rd(bus, MT6768_I2C_REG_EXT_CONF) & 0xFFFFU;
        bus->timing.sda_timing = i2c_rd(bus, MT6768_I2C_REG_SDA_TIMING) & 0xFFFFU;
        bus->timing.io_config = open_drain ? MT6768_I2C_IO_OPEN_DRAIN
                                           : MT6768_I2C_IO_PUSH_PULL;
        bus->timing.preserved_from_hw = true;
    } else {
        bus->timing.timing = MT6768_I2C_FALLBACK_TIMING;
        bus->timing.ltiming = MT6768_I2C_FALLBACK_LTIMING;
        bus->timing.hs = MT6768_I2C_FALLBACK_HS;
        bus->timing.clock_div = MT6768_I2C_FALLBACK_CLK_DIV;
        bus->timing.ext_conf = MT6768_I2C_FALLBACK_EXT_CONF;
        bus->timing.sda_timing = MT6768_I2C_FALLBACK_SDA_TIMING;
        bus->timing.io_config = open_drain ? MT6768_I2C_IO_OPEN_DRAIN
                                           : MT6768_I2C_IO_PUSH_PULL;
        bus->timing.preserved_from_hw = false;
    }

    mt6768_i2c_reset(bus);
    return MT6768_I2C_OK;
}

static int i2c_wait_done(mt6768_i2c_t *bus) {
    const uint32_t done_mask = MT6768_I2C_INTR_TRANSAC_COMP |
                               MT6768_I2C_INTR_ACKERR |
                               MT6768_I2C_INTR_HS_NACKERR |
                               MT6768_I2C_INTR_ARB_LOST;
    uint32_t elapsed = 0U;
    uint32_t stat = 0U;

    while (elapsed <= bus->timeout_us) {
        stat = i2c_rd(bus, MT6768_I2C_REG_INTR_STAT);
        if ((stat & done_mask) != 0U) {
            break;
        }
        i2c_udelay(bus, MT6768_I2C_POLL_STEP_US);
        elapsed += MT6768_I2C_POLL_STEP_US;
    }

    i2c_wr(bus, MT6768_I2C_REG_INTR_STAT, stat ? stat : MT6768_I2C_INTR_ALL);

    if ((stat & done_mask) == 0U) {
        mt6768_i2c_reset(bus);
        return MT6768_I2C_ERR_TIMEOUT;
    }
    if ((stat & MT6768_I2C_INTR_ARB_LOST) != 0U) {
        mt6768_i2c_reset(bus);
        return MT6768_I2C_ERR_ARB;
    }
    if ((stat & (MT6768_I2C_INTR_ACKERR | MT6768_I2C_INTR_HS_NACKERR)) != 0U) {
        i2c_wr(bus, MT6768_I2C_REG_FIFO_ADDR_CLR, MT6768_I2C_FIFO_CLR_EN);
        return MT6768_I2C_ERR_NACK;
    }
    if ((stat & MT6768_I2C_INTR_TRANSAC_COMP) == 0U) {
        mt6768_i2c_reset(bus);
        return MT6768_I2C_ERR_TIMEOUT;
    }
    return MT6768_I2C_OK;
}

int mt6768_i2c_write(mt6768_i2c_t *bus, uint8_t addr7,
                     const uint8_t *tx, size_t tx_len) {
    size_t i;

    if (!bus || !tx || addr7 > 0x7FU || tx_len == 0U || tx_len > MT6768_I2C_FIFO_MAX) {
        return MT6768_I2C_ERR_ARG;
    }

    i2c_wr(bus, MT6768_I2C_REG_INTR_MASK, 0U);
    i2c_wr(bus, MT6768_I2C_REG_INTR_STAT, MT6768_I2C_INTR_ALL);
    i2c_wr(bus, MT6768_I2C_REG_FIFO_ADDR_CLR, MT6768_I2C_FIFO_CLR_EN);

    i2c_wr(bus, MT6768_I2C_REG_CONTROL,
           MT6768_I2C_CTRL_ACKERR_DET_EN | MT6768_I2C_CTRL_CLK_EXT_EN);
    i2c_wr(bus, MT6768_I2C_REG_SLAVE_ADDR, (uint32_t)addr7 << 1);
    i2c_wr(bus, MT6768_I2C_REG_TRANSFER_LEN, (uint32_t)tx_len);
    i2c_wr(bus, MT6768_I2C_REG_TRANSAC_LEN, 1U);
    i2c_wr(bus, MT6768_I2C_REG_DELAY_LEN, MT6768_I2C_DELAY_LEN_DEFAULT);

    for (i = 0U; i < tx_len; ++i) {
        i2c_wr(bus, MT6768_I2C_REG_DATA_PORT, tx[i]);
    }

    i2c_wr(bus, MT6768_I2C_REG_START, MT6768_I2C_START_EN);
    return i2c_wait_done(bus);
}

int mt6768_i2c_read(mt6768_i2c_t *bus, uint8_t addr7,
                    uint8_t *rx, size_t rx_len) {
    int rc;
    size_t i;

    if (!bus || !rx || addr7 > 0x7FU || rx_len == 0U || rx_len > MT6768_I2C_FIFO_MAX) {
        return MT6768_I2C_ERR_ARG;
    }

    i2c_wr(bus, MT6768_I2C_REG_INTR_MASK, 0U);
    i2c_wr(bus, MT6768_I2C_REG_INTR_STAT, MT6768_I2C_INTR_ALL);
    i2c_wr(bus, MT6768_I2C_REG_FIFO_ADDR_CLR, MT6768_I2C_FIFO_CLR_EN);

    i2c_wr(bus, MT6768_I2C_REG_CONTROL,
           MT6768_I2C_CTRL_ACKERR_DET_EN | MT6768_I2C_CTRL_CLK_EXT_EN);
    i2c_wr(bus, MT6768_I2C_REG_SLAVE_ADDR, ((uint32_t)addr7 << 1) | 1U);
    i2c_wr(bus, MT6768_I2C_REG_TRANSFER_LEN, (uint32_t)rx_len);
    i2c_wr(bus, MT6768_I2C_REG_TRANSAC_LEN, 1U);
    i2c_wr(bus, MT6768_I2C_REG_DELAY_LEN, MT6768_I2C_DELAY_LEN_DEFAULT);

    i2c_wr(bus, MT6768_I2C_REG_START, MT6768_I2C_START_EN);
    rc = i2c_wait_done(bus);
    if (rc != MT6768_I2C_OK) {
        return rc;
    }

    for (i = 0U; i < rx_len; ++i) {
        rx[i] = (uint8_t)(i2c_rd(bus, MT6768_I2C_REG_DATA_PORT) & 0xFFU);
    }
    return MT6768_I2C_OK;
}

int mt6768_i2c_write_read(mt6768_i2c_t *bus, uint8_t addr7,
                          const uint8_t *tx, size_t tx_len,
                          uint8_t *rx, size_t rx_len) {
    int rc;
    size_t i;

    if (!bus || !tx || !rx || addr7 > 0x7FU ||
        tx_len == 0U || tx_len > MT6768_I2C_FIFO_MAX ||
        rx_len == 0U || rx_len > MT6768_I2C_FIFO_MAX) {
        return MT6768_I2C_ERR_ARG;
    }

    i2c_wr(bus, MT6768_I2C_REG_INTR_MASK, 0U);
    i2c_wr(bus, MT6768_I2C_REG_INTR_STAT, MT6768_I2C_INTR_ALL);
    i2c_wr(bus, MT6768_I2C_REG_FIFO_ADDR_CLR, MT6768_I2C_FIFO_CLR_EN);

    /* Combined write-then-read with repeated START (aux_len_reg = 1 on MT6768). */
    i2c_wr(bus, MT6768_I2C_REG_CONTROL,
           MT6768_I2C_CTRL_ACKERR_DET_EN |
           MT6768_I2C_CTRL_CLK_EXT_EN |
           MT6768_I2C_CTRL_DIR_CHANGE |
           MT6768_I2C_CTRL_RS);
    i2c_wr(bus, MT6768_I2C_REG_SLAVE_ADDR, (uint32_t)addr7 << 1);
    i2c_wr(bus, MT6768_I2C_REG_TRANSFER_LEN, (uint32_t)tx_len);
    i2c_wr(bus, MT6768_I2C_REG_TRANSFER_LEN_AUX, (uint32_t)rx_len);
    i2c_wr(bus, MT6768_I2C_REG_TRANSAC_LEN, 2U);
    i2c_wr(bus, MT6768_I2C_REG_DELAY_LEN, MT6768_I2C_DELAY_LEN_DEFAULT);

    for (i = 0U; i < tx_len; ++i) {
        i2c_wr(bus, MT6768_I2C_REG_DATA_PORT, tx[i]);
    }

    i2c_wr(bus, MT6768_I2C_REG_START, MT6768_I2C_START_EN);
    rc = i2c_wait_done(bus);
    if (rc != MT6768_I2C_OK) {
        return rc;
    }

    for (i = 0U; i < rx_len; ++i) {
        rx[i] = (uint8_t)(i2c_rd(bus, MT6768_I2C_REG_DATA_PORT) & 0xFFU);
    }
    return MT6768_I2C_OK;
}

int mt6768_i2c_reg_write8(mt6768_i2c_t *bus, uint8_t addr7,
                          uint8_t reg, uint8_t val) {
    uint8_t buf[2];
    buf[0] = reg;
    buf[1] = val;
    return mt6768_i2c_write(bus, addr7, buf, sizeof(buf));
}

int mt6768_i2c_reg_read8(mt6768_i2c_t *bus, uint8_t addr7,
                         uint8_t reg, uint8_t *val) {
    if (!val) {
        return MT6768_I2C_ERR_ARG;
    }
    return mt6768_i2c_write_read(bus, addr7, &reg, 1U, val, 1U);
}
