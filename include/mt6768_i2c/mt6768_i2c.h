/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * mt6768_i2c.h - OS-agnostic MT6768 I2C v2 PIO/FIFO controller driver.
 */
#ifndef MT6768_I2C_H
#define MT6768_I2C_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* MT6768 physical MMIO bases */
#define MT6768_I2C_INFRACFG_PA           0x10001000ULL
#define MT6768_I2C0_PA                   0x11007000ULL
#define MT6768_I2C1_PA                   0x11008000ULL
#define MT6768_I2C2_PA                   0x11009000ULL
#define MT6768_I2C3_PA                   0x1100F000ULL
#define MT6768_I2C_MMIO_SIZE             0x1000ULL

/* INFRACFG_AO clock gate clear register for AP I2C controllers (ifr2_cg_regs) */
#define MT6768_INFRA_CG0_CLR             0x0084U
#define MT6768_INFRA_CG0_I2C_AP_BIT      (1U << 11)

/* MT6768 I2C v2 register offsets (mt_i2c_regs_v2) */
#define MT6768_I2C_REG_DATA_PORT         0x0000U
#define MT6768_I2C_REG_SLAVE_ADDR        0x0004U
#define MT6768_I2C_REG_INTR_MASK         0x0008U
#define MT6768_I2C_REG_INTR_STAT         0x000CU
#define MT6768_I2C_REG_CONTROL           0x0010U
#define MT6768_I2C_REG_TRANSFER_LEN      0x0014U
#define MT6768_I2C_REG_TRANSAC_LEN       0x0018U
#define MT6768_I2C_REG_DELAY_LEN         0x001CU
#define MT6768_I2C_REG_TIMING            0x0020U
#define MT6768_I2C_REG_START             0x0024U
#define MT6768_I2C_REG_EXT_CONF          0x0028U
#define MT6768_I2C_REG_LTIMING           0x002CU
#define MT6768_I2C_REG_HS                0x0030U
#define MT6768_I2C_REG_IO_CONFIG         0x0034U
#define MT6768_I2C_REG_FIFO_ADDR_CLR     0x0038U
#define MT6768_I2C_REG_SDA_TIMING        0x003CU
#define MT6768_I2C_REG_TRANSFER_LEN_AUX  0x0044U
#define MT6768_I2C_REG_CLOCK_DIV         0x0048U
#define MT6768_I2C_REG_SOFTRESET         0x0050U
#define MT6768_I2C_REG_SCL_MIS_COMP      0x0090U
#define MT6768_I2C_REG_FIFO_STAT         0x00F4U
#define MT6768_I2C_REG_DCM_EN            0x0F88U

/* INTR_STAT / INTR_MASK bits */
#define MT6768_I2C_INTR_TRANSAC_COMP     (1U << 0)
#define MT6768_I2C_INTR_ACKERR           (1U << 1)
#define MT6768_I2C_INTR_HS_NACKERR       (1U << 2)
#define MT6768_I2C_INTR_ARB_LOST         (1U << 3)
#define MT6768_I2C_INTR_RS_TRANSFER      (1U << 4)
#define MT6768_I2C_INTR_ALL              0x001FU

/* CONTROL bits */
#define MT6768_I2C_CTRL_RS               (1U << 1)
#define MT6768_I2C_CTRL_DMA_EN           (1U << 2)
#define MT6768_I2C_CTRL_CLK_EXT_EN       (1U << 3)
#define MT6768_I2C_CTRL_DIR_CHANGE       (1U << 4)
#define MT6768_I2C_CTRL_ACKERR_DET_EN    (1U << 5)

/* IO_CONFIG / START / SOFTRESET / FIFO_ADDR_CLR values */
#define MT6768_I2C_IO_PUSH_PULL          0x0000U
#define MT6768_I2C_IO_OPEN_DRAIN         0x0003U
#define MT6768_I2C_START_EN              0x0001U
#define MT6768_I2C_SOFTRESET_EN          0x0001U
#define MT6768_I2C_FIFO_CLR_EN           0x0001U
#define MT6768_I2C_DELAY_LEN_DEFAULT     0x0002U

/* Safe single-shot PIO FIFO capacity (bytes) */
#define MT6768_I2C_FIFO_MAX              8U

/* Return codes */
#define MT6768_I2C_OK                    0
#define MT6768_I2C_ERR_ARG               (-1)
#define MT6768_I2C_ERR_NACK              (-2)
#define MT6768_I2C_ERR_ARB               (-3)
#define MT6768_I2C_ERR_TIMEOUT           (-4)

typedef struct {
    void *ctx;
    uint32_t (*read_i2c)(void *ctx, uint32_t offset);
    void (*write_i2c)(void *ctx, uint32_t offset, uint32_t val);
    void (*write_infra)(void *ctx, uint32_t offset, uint32_t val);
    void (*udelay)(void *ctx, uint32_t us);
} mt6768_i2c_ops_t;

typedef struct {
    uint32_t timing;
    uint32_t ltiming;
    uint32_t hs;
    uint32_t clock_div;
    uint32_t ext_conf;
    uint32_t sda_timing;
    uint32_t io_config;
    bool preserved_from_hw;
} mt6768_i2c_timing_t;

typedef struct {
    mt6768_i2c_ops_t ops;
    mt6768_i2c_timing_t timing;
    uint32_t timeout_us;
    bool open_drain;
} mt6768_i2c_t;

int mt6768_i2c_init(mt6768_i2c_t *bus, const mt6768_i2c_ops_t *ops, bool open_drain);
void mt6768_i2c_reset(mt6768_i2c_t *bus);

int mt6768_i2c_write(mt6768_i2c_t *bus, uint8_t addr7,
                     const uint8_t *tx, size_t tx_len);
int mt6768_i2c_read(mt6768_i2c_t *bus, uint8_t addr7,
                    uint8_t *rx, size_t rx_len);
int mt6768_i2c_write_read(mt6768_i2c_t *bus, uint8_t addr7,
                          const uint8_t *tx, size_t tx_len,
                          uint8_t *rx, size_t rx_len);

int mt6768_i2c_reg_write8(mt6768_i2c_t *bus, uint8_t addr7,
                          uint8_t reg, uint8_t val);
int mt6768_i2c_reg_read8(mt6768_i2c_t *bus, uint8_t addr7,
                         uint8_t reg, uint8_t *val);

#ifdef __cplusplus
}
#endif

#endif /* MT6768_I2C_H */
