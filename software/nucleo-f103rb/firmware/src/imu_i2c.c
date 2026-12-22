#include "imu_i2c.h"

#include "board_clock.h"
#include "stm32f1xx.h"

#define SCL_PIN (1U << 6U)
#define SDA_PIN (1U << 7U)
#define I2C_PIN_CONFIG_MASK ((0xFU << 24U) | (0xFU << 28U))
#define GPIO_OPEN_DRAIN_2MHZ 0x6U
#define GPIO_AF_OPEN_DRAIN_2MHZ 0xEU

/* MPU-6050 supports I2C Fast-mode, which also avoids ST ES096 §2.8.5. */
#define I2C_FAST_MAX_HZ 400000U
#define I2C_FAST_RISE_NS 300U
#define I2C_FLAG_TIMEOUT_US 1000U
#define I2C_TRANSFER_TIMEOUT_US 10000U
#define I2C_RECOVERY_EDGE_TIMEOUT_US 250U
#define I2C_RECOVERY_HALF_PERIOD_US 5U
#define I2C_BUS_CLEAR_MAX_PULSES 9U
#define I2C_OAR1_REQUIRED_BIT (1U << 14U)
#define I2C_ERROR_FLAGS (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR | I2C_SR1_TIMEOUT)

#ifdef IMU_I2C_TEST
/* Mock the hardware side effects of SR2/DR access and the clock in host tests. */
uint32_t imu_i2c_test_cycles(void);
uint32_t imu_i2c_test_read_sr2(void);
uint8_t imu_i2c_test_read_dr(void);
void imu_i2c_test_write_dr(uint8_t value);
#define I2C_CYCLES() imu_i2c_test_cycles()
#define READ_SR2() imu_i2c_test_read_sr2()
#define READ_DR() imu_i2c_test_read_dr()
#define WRITE_DR(value) imu_i2c_test_write_dr(value)
#else
#define I2C_CYCLES() (DWT->CYCCNT)
#define READ_SR2() (I2C1->SR2)
#define READ_DR() ((uint8_t)I2C1->DR)
#define WRITE_DR(value) (I2C1->DR = (value))
#endif

static uint32_t us_to_cycles(uint32_t us)
{
    return us * (SystemCoreClock / 1000000U);
}

/* Stable numeric values are decoded by the host's IMU telemetry. */
enum
{
    OP_INIT = 1,
    OP_READ,
    OP_WRITE
};
enum
{
    STAGE_NONE,
    STAGE_RECOVERY,
    STAGE_PERIPHERAL,
    STAGE_IDLE,
    STAGE_START_WRITE,
    STAGE_ADDRESS_WRITE,
    STAGE_REGISTER,
    STAGE_DATA_WRITE,
    STAGE_START_READ,
    STAGE_ADDRESS_READ,
    STAGE_RECEIVE,
    STAGE_LAST_BYTE,
    STAGE_STOP,
    STAGE_IDENTITY
};
enum
{
    FAIL_STAGE_TIMEOUT = 1,
    FAIL_TRANSFER_TIMEOUT,
    FAIL_HW,
    FAIL_BUS_RECOVERY,
    FAIL_PERIPHERAL_OFF,
    FAIL_IDENTITY
};

static imu_i2c_failure_t last_failure;
static uint8_t operation, register_address;

static bool record_failure(uint8_t stage, uint8_t reason, uint32_t transfer_cycles,
                           uint32_t stage_cycles, uint16_t sr1, uint8_t detail)
{
    if (stage == STAGE_NONE)
    {
        return false; /* Ignore STOP while cleaning up the original failure. */
    }
    const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    if (++last_failure.sequence == 0U)
    {
        ++last_failure.sequence;
    }
    last_failure.transfer_us = transfer_cycles / cycles_per_us;
    last_failure.stage_us = stage_cycles / cycles_per_us;
    /* Capture SR1 before SR2; reading both may clear ADDR on STM32F1. */
    last_failure.sr1 = sr1;
    last_failure.sr2 = (uint16_t)I2C1->SR2;
    last_failure.cr1 = (uint16_t)I2C1->CR1;
    last_failure.pin_levels = (uint16_t)(GPIOB->IDR & (SCL_PIN | SDA_PIN));
    last_failure.operation = operation;
    last_failure.stage = stage;
    last_failure.reason = reason;
    last_failure.reg = register_address;
    last_failure.detail = detail;
    return false;
}

imu_i2c_failure_t imu_i2c_last_failure(void)
{
    return last_failure;
}

void imu_i2c_unexpected_identity(uint8_t actual)
{
    (void)record_failure(STAGE_IDENTITY, FAIL_IDENTITY, 0U, 0U, (uint16_t)I2C1->SR1, actual);
}

static void recovery_delay(void)
{
    const uint32_t start = I2C_CYCLES();
    while (I2C_CYCLES() - start < us_to_cycles(I2C_RECOVERY_HALF_PERIOD_US))
    {
    }
}

static void configure_pins(uint32_t mode)
{
    GPIOB->CRL = (GPIOB->CRL & ~I2C_PIN_CONFIG_MASK) | (mode << 24U) | (mode << 28U);
}

static bool wait_pin(uint32_t pin, bool high)
{
    const uint32_t start = I2C_CYCLES();
    while (((GPIOB->IDR & pin) != 0U) != high)
    {
        if (I2C_CYCLES() - start >= us_to_cycles(I2C_RECOVERY_EDGE_TIMEOUT_US))
        {
            return false;
        }
    }
    return true;
}

static bool clear_stuck_sda(void)
{
    /* UM10204 §3.1.16: leave SDA released and clock the target until it lets
     * go of SDA. A held-low SCL prevents bus clear. */
    if (!wait_pin(SCL_PIN, true))
    {
        return false;
    }

    for (unsigned pulse = 0; pulse < I2C_BUS_CLEAR_MAX_PULSES; ++pulse)
    {
        GPIOB->BRR = SCL_PIN;
        recovery_delay();
        GPIOB->BSRR = SCL_PIN;
        if (!wait_pin(SCL_PIN, true))
        {
            return false;
        }
        recovery_delay();
        if (GPIOB->IDR & SDA_PIN)
        {
            return true;
        }
    }
    return false;
}

static bool apply_busy_erratum_workaround(void)
{
    /* ST ES096 §2.8.7: with both wires idle, force a transition on each
     * before switching back to I2C1 and issuing SWRST. */
    GPIOB->BRR = SDA_PIN;
    if (!wait_pin(SDA_PIN, false))
    {
        return false;
    }
    recovery_delay();
    GPIOB->BRR = SCL_PIN;
    if (!wait_pin(SCL_PIN, false))
    {
        return false;
    }
    recovery_delay();
    GPIOB->BSRR = SCL_PIN;
    if (!wait_pin(SCL_PIN, true))
    {
        return false;
    }
    recovery_delay();
    GPIOB->BSRR = SDA_PIN;
    if (!wait_pin(SDA_PIN, true))
    {
        return false;
    }
    recovery_delay();
    return true;
}

static bool recover_lines(void)
{
    if (!wait_pin(SCL_PIN, true))
    {
        return false;
    }
    if (!wait_pin(SDA_PIN, true) && !clear_stuck_sda())
    {
        return false;
    }
    if ((GPIOB->IDR & (SCL_PIN | SDA_PIN)) != (SCL_PIN | SDA_PIN))
    {
        return false;
    }
    return apply_busy_erratum_workaround();
}

static void reset_peripheral(void)
{
    I2C1->CR1 = I2C_CR1_SWRST;
    I2C1->CR1 = 0U;
}

bool imu_i2c_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;

    I2C1->CR1 = 0U;
    GPIOB->BSRR = SCL_PIN | SDA_PIN;
    configure_pins(GPIO_OPEN_DRAIN_2MHZ);
    operation = OP_INIT;
    register_address = 0U;
    const uint32_t recovery_started_cycle = I2C_CYCLES();
    const bool released = recover_lines();
    if (!released)
    {
        const uint32_t elapsed_cycles = I2C_CYCLES() - recovery_started_cycle;
        (void)record_failure(STAGE_RECOVERY, FAIL_BUS_RECOVERY, elapsed_cycles, elapsed_cycles,
                             (uint16_t)I2C1->SR1, 0U);
    }
    GPIOB->BSRR = SCL_PIN | SDA_PIN;

    /* The board uses the reset I2C1 pin map, PB6=SCL and PB7=SDA. */
    configure_pins(GPIO_AF_OPEN_DRAIN_2MHZ);
    reset_peripheral();
    if (!released)
    {
        return false;
    }

    const uint32_t apb1_hz = board_apb1_clock_hz();
    const uint32_t apb1_mhz = apb1_hz / 1000000U;
    I2C1->CR2 = apb1_mhz;
    I2C1->OAR1 = I2C_OAR1_REQUIRED_BIT;
    /* Fast-mode with DUTY=0: tLOW/tHIGH=2. Round the divider up to stay
     * within the bus limit. At APB1=32 MHz, CCR=27 gives about 395 kHz. */
    const uint32_t divisor = 3U * I2C_FAST_MAX_HZ;
    const uint32_t ccr = (apb1_hz + divisor - 1U) / divisor;
    I2C1->CCR = I2C_CCR_FS | ccr;
    I2C1->TRISE = (apb1_mhz * I2C_FAST_RISE_NS) / 1000U + 1U;
    I2C1->CR1 = I2C_CR1_PE;
    return true;
}

static bool wait_status(const volatile uint32_t *reg, uint32_t mask, bool set,
                        uint32_t transfer_started, uint8_t stage)
{
    const uint32_t stage_started = I2C_CYCLES();
    for (;;)
    {
        const uint32_t now_cycle = I2C_CYCLES();
        if (now_cycle - transfer_started >= us_to_cycles(I2C_TRANSFER_TIMEOUT_US))
        {
            return record_failure(stage, FAIL_TRANSFER_TIMEOUT, now_cycle - transfer_started,
                                  now_cycle - stage_started, (uint16_t)I2C1->SR1, 0U);
        }

        /* Read the current flags before declaring a stage timeout. The
         * peripheral can finish while a higher-priority task runs. */
        const uint32_t status = I2C1->SR1;
        if (status & I2C_ERROR_FLAGS)
        {
            return record_failure(stage, FAIL_HW, now_cycle - transfer_started,
                                  now_cycle - stage_started, (uint16_t)status, 0U);
        }
        const uint32_t value = reg == &I2C1->SR1 ? status : reg == &I2C1->SR2 ? READ_SR2() : *reg;
        if (((value & mask) != 0U) == set)
        {
            return true;
        }
        if (now_cycle - stage_started >= us_to_cycles(I2C_FLAG_TIMEOUT_US))
        {
            return record_failure(stage, FAIL_STAGE_TIMEOUT, now_cycle - transfer_started,
                                  now_cycle - stage_started, (uint16_t)status, 0U);
        }
    }
}

static bool wait_event(uint32_t flag, uint32_t started_cycle, uint8_t stage)
{
    return wait_status(&I2C1->SR1, flag, true, started_cycle, stage);
}

static void clear_address(void)
{
    (void)I2C1->SR1;
    (void)READ_SR2();
}

static bool finish_transfer(uint32_t started_cycle, uint8_t stage)
{
    return wait_status(&I2C1->CR1, I2C_CR1_STOP, false, started_cycle, stage);
}

static bool abort_transfer(void)
{
    /* Release an owned transfer if possible. A stuck START or bus error
     * still gets SWRST; the next IMU probe also recovers the physical lines. */
    if ((READ_SR2() & I2C_SR2_MSL) && !(I2C1->CR1 & I2C_CR1_START))
    {
        I2C1->SR1 = 0U;
        I2C1->CR1 |= I2C_CR1_STOP;
        (void)finish_transfer(I2C_CYCLES(), STAGE_NONE);
    }
    reset_peripheral();
    return false;
}

static bool address_device(uint8_t address_byte, uint32_t started_cycle)
{
    I2C1->CR1 |= I2C_CR1_START;
    const bool read = (address_byte & 1U) != 0U;
    if (!wait_event(I2C_SR1_SB, started_cycle, read ? STAGE_START_READ : STAGE_START_WRITE))
    {
        return false;
    }
    WRITE_DR(address_byte);
    return wait_event(I2C_SR1_ADDR, started_cycle, read ? STAGE_ADDRESS_READ : STAGE_ADDRESS_WRITE);
}

static bool select_register(uint8_t address, uint8_t reg, uint32_t started_cycle)
{
    if (!(I2C1->CR1 & I2C_CR1_PE))
    {
        return record_failure(STAGE_PERIPHERAL, FAIL_PERIPHERAL_OFF, 0U, 0U, (uint16_t)I2C1->SR1,
                              0U);
    }
    if (!wait_status(&I2C1->SR2, I2C_SR2_BUSY, false, started_cycle, STAGE_IDLE)
        || !address_device((uint8_t)(address << 1U), started_cycle))
    {
        return false;
    }
    clear_address();
    WRITE_DR(reg);
    return wait_event(I2C_SR1_BTF, started_cycle, STAGE_REGISTER);
}

bool imu_i2c_write(uint8_t address, uint8_t reg, uint8_t value)
{
    const uint32_t started_cycle = I2C_CYCLES();
    operation = OP_WRITE;
    register_address = reg;
    if (!select_register(address, reg, started_cycle))
    {
        return abort_transfer();
    }
    WRITE_DR(value);
    if (!wait_event(I2C_SR1_BTF, started_cycle, STAGE_DATA_WRITE))
    {
        return abort_transfer();
    }

    I2C1->CR1 |= I2C_CR1_STOP;
    return finish_transfer(started_cycle, STAGE_STOP) || abort_transfer();
}

static bool receive_one(uint8_t *data, uint32_t started_cycle)
{
    /* AN2824 EV6_3: issue STOP before the single byte can be ACKed. */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    I2C1->CR1 &= ~I2C_CR1_ACK;
    clear_address();
    I2C1->CR1 |= I2C_CR1_STOP;
    __set_PRIMASK(primask);

    if (!wait_event(I2C_SR1_RXNE, started_cycle, STAGE_LAST_BYTE))
    {
        return false;
    }
    *data = READ_DR();
    return true;
}

static bool receive_multiple(uint8_t *data, size_t length, uint32_t started_cycle)
{
    clear_address();
    while (length > 3U)
    {
        /* BTF holds SCL low while both receive registers are full. This
         * tolerates preemption between the polling iterations. */
        if (!wait_event(I2C_SR1_BTF, started_cycle, STAGE_RECEIVE))
        {
            return false;
        }
        *data++ = READ_DR();
        --length;
    }
    if (!wait_event(I2C_SR1_BTF, started_cycle, STAGE_RECEIVE))
    {
        return false;
    }

    /* ST ES096 §2.8.2: mask IRQs across the final BTF/STOP sequence. */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    I2C1->CR1 &= ~I2C_CR1_ACK;
    *data++ = READ_DR();
    I2C1->CR1 |= I2C_CR1_STOP;
    *data++ = READ_DR();
    __set_PRIMASK(primask);

    if (!wait_event(I2C_SR1_RXNE, started_cycle, STAGE_LAST_BYTE))
    {
        return false;
    }
    *data = READ_DR();
    return true;
}

bool imu_i2c_read(uint8_t address, uint8_t reg, uint8_t *data, size_t length)
{
    if (!data || (length != 1U && length < 3U))
    {
        return false;
    }

    const uint32_t started_cycle = I2C_CYCLES();
    operation = OP_READ;
    register_address = reg;
    if (!select_register(address, reg, started_cycle))
    {
        return abort_transfer();
    }
    if (length > 1U)
    {
        I2C1->CR1 |= I2C_CR1_ACK;
    }
    if (!address_device((uint8_t)((address << 1U) | 1U), started_cycle))
    {
        return abort_transfer();
    }

    const bool received = length == 1U ? receive_one(data, started_cycle)
                                       : receive_multiple(data, length, started_cycle);
    if (!received || !finish_transfer(started_cycle, STAGE_STOP))
    {
        return abort_transfer();
    }
    return true;
}
