/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Host unit tests for mt6768_i2c.c.
 */
#include "mt6768_i2c/mt6768_i2c.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint32_t regs[0x400];
    uint32_t infra_cg0_clr;
    uint32_t soft_resets;
    uint32_t udelay_calls;

    uint8_t tx_fifo[16];
    size_t tx_count;
    uint8_t rx_fifo[16];
    size_t rx_pos;
    size_t rx_count;

    /* Simulated KTD3137 at 0x37 */
    uint8_t ktd_regs[256];
    bool force_timeout;
    bool force_arb_lost;
} mock_i2c_t;

static uint32_t mock_read_i2c(void *ctx, uint32_t off) {
    mock_i2c_t *m = (mock_i2c_t *)ctx;
    if (off == MT6768_I2C_REG_DATA_PORT) {
        assert(m->rx_pos < m->rx_count);
        return m->rx_fifo[m->rx_pos++];
    }
    assert((off >> 2) < 0x400U);
    return m->regs[off >> 2];
}

static void mock_execute_start(mock_i2c_t *m) {
    uint32_t ctrl = m->regs[MT6768_I2C_REG_CONTROL >> 2];
    uint32_t slave = m->regs[MT6768_I2C_REG_SLAVE_ADDR >> 2];
    uint32_t tlen = m->regs[MT6768_I2C_REG_TRANSFER_LEN >> 2];
    uint32_t aux = m->regs[MT6768_I2C_REG_TRANSFER_LEN_AUX >> 2];
    uint32_t transac = m->regs[MT6768_I2C_REG_TRANSAC_LEN >> 2];
    uint8_t addr7 = (uint8_t)((slave >> 1) & 0x7FU);
    bool is_read = (slave & 1U) != 0U;

    /* PIO mode must never enable DMA */
    assert((ctrl & MT6768_I2C_CTRL_DMA_EN) == 0U);

    if (m->force_timeout) {
        m->regs[MT6768_I2C_REG_INTR_STAT >> 2] = 0U;
        return;
    }
    if (m->force_arb_lost) {
        m->regs[MT6768_I2C_REG_INTR_STAT >> 2] = MT6768_I2C_INTR_ARB_LOST;
        return;
    }

    if (addr7 != 0x37U) {
        m->regs[MT6768_I2C_REG_INTR_STAT >> 2] = MT6768_I2C_INTR_ACKERR;
        return;
    }

    if ((ctrl & (MT6768_I2C_CTRL_DIR_CHANGE | MT6768_I2C_CTRL_RS)) ==
        (MT6768_I2C_CTRL_DIR_CHANGE | MT6768_I2C_CTRL_RS)) {
        assert(!is_read);
        assert(transac == 2U);
        assert(tlen == 1U && m->tx_count == 1U);
        assert(aux >= 1U && aux <= MT6768_I2C_FIFO_MAX);
        uint8_t reg = m->tx_fifo[0];
        m->rx_pos = 0U;
        m->rx_count = aux;
        for (size_t i = 0U; i < aux; ++i) {
            m->rx_fifo[i] = m->ktd_regs[(uint8_t)(reg + i)];
        }
        m->regs[MT6768_I2C_REG_INTR_STAT >> 2] = MT6768_I2C_INTR_TRANSAC_COMP;
        return;
    }

    if (is_read) {
        assert(transac == 1U);
        m->rx_pos = 0U;
        m->rx_count = tlen;
        for (size_t i = 0U; i < tlen; ++i) {
            m->rx_fifo[i] = m->ktd_regs[i];
        }
        m->regs[MT6768_I2C_REG_INTR_STAT >> 2] = MT6768_I2C_INTR_TRANSAC_COMP;
        return;
    }

    /* Write */
    assert(transac == 1U);
    assert(m->tx_count == tlen);
    if (tlen >= 2U) {
        uint8_t reg = m->tx_fifo[0];
        for (size_t i = 1U; i < tlen; ++i) {
            m->ktd_regs[(uint8_t)(reg + i - 1U)] = m->tx_fifo[i];
        }
    }
    m->regs[MT6768_I2C_REG_INTR_STAT >> 2] = MT6768_I2C_INTR_TRANSAC_COMP;
}

static void mock_write_i2c(void *ctx, uint32_t off, uint32_t val) {
    mock_i2c_t *m = (mock_i2c_t *)ctx;
    if (off == MT6768_I2C_REG_DATA_PORT) {
        assert(m->tx_count < sizeof(m->tx_fifo));
        m->tx_fifo[m->tx_count++] = (uint8_t)(val & 0xFFU);
        return;
    }
    if (off == MT6768_I2C_REG_FIFO_ADDR_CLR && (val & MT6768_I2C_FIFO_CLR_EN)) {
        m->tx_count = 0U;
        m->rx_pos = 0U;
        m->rx_count = 0U;
        return;
    }
    if (off == MT6768_I2C_REG_INTR_STAT) {
        m->regs[off >> 2] &= ~val;
        return;
    }
    if (off == MT6768_I2C_REG_SOFTRESET && (val & MT6768_I2C_SOFTRESET_EN)) {
        m->soft_resets++;
        m->regs[MT6768_I2C_REG_TIMING >> 2] = 0U;
        m->regs[MT6768_I2C_REG_LTIMING >> 2] = 0U;
        m->regs[MT6768_I2C_REG_CLOCK_DIV >> 2] = 0U;
        m->regs[MT6768_I2C_REG_IO_CONFIG >> 2] = 0U;
    }
    assert((off >> 2) < 0x400U);
    m->regs[off >> 2] = val;
    if (off == MT6768_I2C_REG_START && (val & MT6768_I2C_START_EN)) {
        mock_execute_start(m);
    }
}

static void mock_write_infra(void *ctx, uint32_t off, uint32_t val) {
    mock_i2c_t *m = (mock_i2c_t *)ctx;
    assert(off == MT6768_INFRA_CG0_CLR);
    m->infra_cg0_clr |= val;
}

static void mock_udelay(void *ctx, uint32_t us) {
    mock_i2c_t *m = (mock_i2c_t *)ctx;
    (void)us;
    m->udelay_calls++;
}

int main(void) {
    mock_i2c_t mock;
    mt6768_i2c_t bus;
    mt6768_i2c_ops_t ops;
    uint8_t val = 0U;
    uint8_t pair[2] = {0U, 0U};

    /* 1. Bootloader timing preservation + clock un-gate */
    memset(&mock, 0, sizeof(mock));
    mock.regs[MT6768_I2C_REG_TIMING >> 2] = 0x0115U;
    mock.regs[MT6768_I2C_REG_LTIMING >> 2] = 0x011AU;
    mock.regs[MT6768_I2C_REG_CLOCK_DIV >> 2] = 0x0005U;
    mock.regs[MT6768_I2C_REG_EXT_CONF >> 2] = 0x1800U;
    mock.ktd_regs[0x00] = 0x18U;
    mock.ktd_regs[0x04] = 0x07U;
    mock.ktd_regs[0x05] = 0x80U;

    ops.ctx = &mock;
    ops.read_i2c = mock_read_i2c;
    ops.write_i2c = mock_write_i2c;
    ops.write_infra = mock_write_infra;
    ops.udelay = mock_udelay;

    assert(mt6768_i2c_init(&bus, &ops, true) == MT6768_I2C_OK);
    assert((mock.infra_cg0_clr & MT6768_INFRA_CG0_I2C_AP_BIT) != 0U);
    assert(bus.timing.preserved_from_hw);
    assert(mock.regs[MT6768_I2C_REG_TIMING >> 2] == 0x0115U);
    assert(mock.regs[MT6768_I2C_REG_LTIMING >> 2] == 0x011AU);
    assert(mock.regs[MT6768_I2C_REG_CLOCK_DIV >> 2] == 0x0005U);
    assert(mock.regs[MT6768_I2C_REG_IO_CONFIG >> 2] == MT6768_I2C_IO_OPEN_DRAIN);

    /* 2. Combined write-read (reg_read8) & write (reg_write8) */
    assert(mt6768_i2c_reg_read8(&bus, 0x37U, 0x00U, &val) == MT6768_I2C_OK);
    assert(val == 0x18U);

    assert(mt6768_i2c_reg_write8(&bus, 0x37U, 0x04U, 0x05U) == MT6768_I2C_OK);
    assert(mt6768_i2c_reg_write8(&bus, 0x37U, 0x05U, 0xA0U) == MT6768_I2C_OK);
    assert(mt6768_i2c_write_read(&bus, 0x37U, (const uint8_t[]){0x04U}, 1U, pair, 2U) == MT6768_I2C_OK);
    assert(pair[0] == 0x05U && pair[1] == 0xA0U);

    /* 3. Standalone read */
    assert(mt6768_i2c_read(&bus, 0x37U, &val, 1U) == MT6768_I2C_OK);
    assert(val == 0x18U);

    /* 4. NACK on absent slave (0x36 LM3697 not present on KTD3137 board) */
    assert(mt6768_i2c_reg_read8(&bus, 0x36U, 0x00U, &val) == MT6768_I2C_ERR_NACK);

    /* 5. Timeout triggers soft reset and restores timing */
    uint32_t resets_before = mock.soft_resets;
    mock.force_timeout = true;
    bus.timeout_us = 100U;
    assert(mt6768_i2c_reg_read8(&bus, 0x37U, 0x00U, &val) == MT6768_I2C_ERR_TIMEOUT);
    assert(mock.soft_resets == resets_before + 1U);
    assert(mock.regs[MT6768_I2C_REG_TIMING >> 2] == 0x0115U);
    mock.force_timeout = false;

    /* 6. Arbitration lost triggers reset */
    resets_before = mock.soft_resets;
    mock.force_arb_lost = true;
    assert(mt6768_i2c_reg_write8(&bus, 0x37U, 0x02U, 0x01U) == MT6768_I2C_ERR_ARB);
    assert(mock.soft_resets == resets_before + 1U);
    mock.force_arb_lost = false;

    /* 7. Cold fallback timing when TIMING == 0 */
    memset(&mock, 0, sizeof(mock));
    assert(mt6768_i2c_init(&bus, &ops, false) == MT6768_I2C_OK);
    assert(!bus.timing.preserved_from_hw);
    assert(mock.regs[MT6768_I2C_REG_TIMING >> 2] != 0U);
    assert(mock.regs[MT6768_I2C_REG_IO_CONFIG >> 2] == MT6768_I2C_IO_PUSH_PULL);

    /* 8. Invalid argument checks */
    assert(mt6768_i2c_write(&bus, 0x80U, pair, 1U) == MT6768_I2C_ERR_ARG);
    assert(mt6768_i2c_write(&bus, 0x37U, pair, 0U) == MT6768_I2C_ERR_ARG);
    assert(mt6768_i2c_write(&bus, 0x37U, pair, 9U) == MT6768_I2C_ERR_ARG);
    assert(mt6768_i2c_reg_read8(&bus, 0x37U, 0x00U, NULL) == MT6768_I2C_ERR_ARG);

    puts("PASS: test_mt6768_i2c");
    return 0;
}
