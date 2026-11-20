#include "imu_device.h"
#include "stm32f1xx.h"

#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

I2C_Type i2c;
GPIO_Type gpiob;
RCC_Type rcc;
Debug_Type debug;
DWT_Type dwt;
DMA_Type dma;
DMA_Channel_Type dma_channel7;
uint32_t SystemCoreClock = 64000000U;

#define SCL (1U << 6)
#define SDA (1U << 7)

static uint32_t cycles, primask, gpio_output = SCL | SDA;
static uint8_t registers[128], selected_register;
static unsigned starts, stops, received, writes, gpio_scl_low_writes;
static unsigned sda_release_after_pulses;
static bool read_address, expect_register, recovering, hold_sda, hold_scl;
static bool suppress_start, nack_address, suppress_receive;
static uint32_t poll_step_us = 1U;
static bool dma_irq_enabled, dma_error;
static unsigned dma_completions;
static uint32_t next_dma_byte;
static uint32_t pause_before_dma_irq_us, pause_after_dma_irq_us;

uint32_t board_apb1_clock_hz(void) { return 32000000U; }
uint32_t __get_PRIMASK(void) { return primask; }
void __disable_irq(void) { primask = 1U; }
void __set_PRIMASK(uint32_t value) { primask = value; }
uint32_t imu_i2c_test_irq_cycles(void) { return cycles; }
void NVIC_ClearPendingIRQ(int irq) { assert(irq == DMA1_Channel7_IRQn); }
void NVIC_SetPriority(int irq, uint32_t priority) { assert(irq == DMA1_Channel7_IRQn && priority == 5U); }
void NVIC_EnableIRQ(int irq) { assert(irq == DMA1_Channel7_IRQn); dma_irq_enabled = true; }

static void simulate_dma(void)
{
    if (dma.IFCR & DMA_IFCR_CGIF7) dma.ISR &= ~(DMA_ISR_TCIF7 | DMA_ISR_TEIF7);
    dma.IFCR = 0U;
    if (!(dma_channel7.CCR & DMA_CCR_EN) || !(i2c.SR1 & I2C_SR1_RXNE)) return;
    if ((int32_t)(cycles - next_dma_byte) < 0) return;

    assert(dma_irq_enabled && (rcc.AHBENR & RCC_AHBENR_DMA1EN));
    assert(dma_channel7.CPAR == (uintptr_t)&i2c.DR);
    assert((i2c.CR2 & (I2C_CR2_DMAEN | I2C_CR2_LAST)) == (I2C_CR2_DMAEN | I2C_CR2_LAST));
    assert(dma_channel7.CCR == (DMA_CCR_EN | DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_TEIE));
    uint8_t *const destination = (uint8_t *)dma_channel7.CMAR;
    destination[received] = registers[selected_register + received];
    ++received;
    --dma_channel7.CNDTR;
    next_dma_byte = cycles + 113U * 64U; /* A byte plus ACK at 80 kHz. */
    if (dma_error) dma.ISR = DMA_ISR_TEIF7;
    else if (dma_channel7.CNDTR == 0U) {
        i2c.SR1 &= ~(I2C_SR1_RXNE | I2C_SR1_BTF);
        dma.ISR = DMA_ISR_TCIF7;
    }
    if (!(dma.ISR & (DMA_ISR_TCIF7 | DMA_ISR_TEIF7))) return;

    assert(!primask);
    cycles += pause_before_dma_irq_us * 64U;
    DMA1_Channel7_IRQHandler();
    assert(!(dma_channel7.CCR & DMA_CCR_EN));
    if (!dma_error) {
        assert(i2c.CR1 & I2C_CR1_STOP);
        ++dma_completions;
    }
    cycles += pause_after_dma_irq_us * 64U;
}

uint32_t imu_i2c_test_cycles(void)
{
    cycles += poll_step_us * 64U;
    if (gpiob.BRR & SCL) ++gpio_scl_low_writes;
    const uint32_t previous_output = gpio_output;
    gpio_output = (gpio_output & ~gpiob.BRR) | gpiob.BSRR;
    if (hold_sda && !hold_scl && !(previous_output & SCL) && (gpio_output & SCL) &&
        sda_release_after_pulses > 0U && --sda_release_after_pulses == 0U) {
        hold_sda = false;
    }
    gpiob.IDR = gpio_output;
    if (hold_sda) gpiob.IDR &= ~SDA;
    if (hold_scl) gpiob.IDR &= ~SCL;
    gpiob.BSRR = gpiob.BRR = 0U;
    if (recovering && (i2c.CR1 & I2C_CR1_PE)) {
        i2c.SR1 = i2c.SR2 = 0U;
        recovering = false;
    }
    if ((i2c.CR1 & I2C_CR1_START) && !suppress_start && !(i2c.SR1 & I2C_SR1_SB)) {
        i2c.SR1 = I2C_SR1_SB;
        i2c.SR2 = I2C_SR2_BUSY | I2C_SR2_MSL;
        ++starts;
    }
    simulate_dma();
    if ((i2c.CR1 & I2C_CR1_STOP) && !primask) {
        i2c.CR1 &= ~I2C_CR1_STOP;
        i2c.SR2 = 0U;
        ++stops;
    }
    return cycles;
}

uint32_t imu_i2c_test_read_sr2(void)
{
    if (i2c.SR1 & I2C_SR1_ADDR) {
        if (read_address && selected_register == 0x75U)
            assert(primask && !(i2c.CR1 & I2C_CR1_ACK) && !(i2c.CR1 & I2C_CR1_STOP));
        if (read_address && selected_register == 0x3BU) {
            assert(i2c.CR1 & I2C_CR1_ACK);
            assert(dma_channel7.CCR & DMA_CCR_EN);
            assert(dma_channel7.CNDTR == 14U);
            next_dma_byte = cycles + 113U * 64U;
        }
        i2c.SR1 = read_address && !suppress_receive ?
                  (I2C_SR1_RXNE | I2C_SR1_BTF) : 0U;
    }
    return i2c.SR2;
}

void imu_i2c_test_write_dr(uint8_t value)
{
    if (i2c.SR1 & I2C_SR1_SB) {
        assert(value == 0xD0U || value == 0xD1U);
        i2c.CR1 &= ~I2C_CR1_START;
        read_address = value == 0xD1U;
        expect_register = !read_address;
        received = 0U;
        i2c.SR1 = nack_address ? I2C_SR1_AF : I2C_SR1_ADDR;
    } else {
        if (expect_register) selected_register = value;
        else {
            registers[selected_register] = value;
            ++writes;
        }
        expect_register = false;
        i2c.SR1 = I2C_SR1_BTF;
    }
}

uint8_t imu_i2c_test_read_dr(void)
{
    assert(read_address && selected_register == 0x75U);
    assert(!(dma_channel7.CCR & DMA_CCR_EN));
    return registers[selected_register + received++];
}

static void assert_dma_stopped(void)
{
    assert(!(dma_channel7.CCR & DMA_CCR_EN));
    assert(!(i2c.CR2 & (I2C_CR2_DMAEN | I2C_CR2_LAST)));
    assert(!primask);
}

static bool initialize(imu_device_t *device)
{
    recovering = true;
    return imu_device_init(device);
}

int main(void)
{
    imu_device_t device = {0};
    assert(!device.ready);
    registers[0x75] = 0x68U;
    gpiob.CRL = 0xABCDEFU;
    gpiob.IDR = SCL | SDA;
    assert(initialize(&device) && device.ready);
    assert(gpio_scl_low_writes == 1U); /* Only the ES096 idle-bus transition. */
    assert(gpiob.CRL == 0xEEABCDEFU && (rcc.APB1ENR & RCC_APB1ENR_I2C1EN));
    assert(i2c.CR2 == 32U && i2c.CCR == 200U && i2c.TRISE == 33U);
    assert(starts == 7U && stops == 6U && writes == 5U && !primask);
    assert(registers[0x6B] == 1U && registers[0x1A] == 3U && registers[0x19] == 9U);
    assert(registers[0x1B] == 0U && registers[0x1C] == 0U);

    const uint8_t sample_bytes[] = {0x40,0, 0xFF,0xFE, 0,3, 0x80,0, 0,5, 0xFF,0xFA, 0,7};
    memcpy(registers + 0x3B, sample_bytes, sizeof sample_bytes);
    imu_raw_sample_t sample = {0};
    imu_device_t uninitialized_device = {0};
    assert(!uninitialized_device.ready && !imu_device_read(&uninitialized_device, &sample));
    uint32_t begin = cycles;
    assert(imu_device_read(&device, &sample));
    assert(cycles - begin > 1000U * 64U && cycles - begin < 2000U * 64U);
    assert(starts == 9U && stops == 7U && received == 14U && !primask);
    assert(dma_completions == 1U);
    assert_dma_stopped();
    assert(sample.accel_x == 16384 && sample.accel_y == -2 && sample.accel_z == 3);
    assert(sample.temperature == -32768 && sample.gyro_x == 5 && sample.gyro_y == -6 && sample.gyro_z == 7);

    begin = cycles;
    suppress_receive = true;
    assert(!imu_device_read(&device, &sample) && !device.ready);
    assert(sample.gyro_z == 7 && i2c.CR1 == 0U && !primask);
    assert(cycles - begin >= 1000U * 64U && cycles - begin < 2000U * 64U);
    assert(device.failure.sequence == 1U && device.failure.reg == 0x3BU);
    assert(device.failure.operation == 2U && device.failure.stage == 10U &&
           device.failure.reason == 1U && device.failure.stage_us >= 1000U);
    assert_dma_stopped();
    suppress_receive = false;
    assert(initialize(&device) && imu_device_read(&device, &sample));

    assert(device.failure.sequence == 1U); /* Retain evidence across recovery. */
    /* Delays spread across successful flags must still hit the transaction cap. */
    poll_step_us = 800U;
    assert(!imu_device_read(&device, &sample) && i2c.CR1 == 0U && !primask);
    assert(device.failure.sequence == 2U && device.failure.reason == 2U &&
           device.failure.transfer_us >= 10000U);
    poll_step_us = 1U;
    assert(initialize(&device));

    nack_address = true;
    assert(!imu_device_read(&device, &sample) && i2c.CR1 == 0U);
    assert(device.failure.sequence == 3U && device.failure.stage == 5U &&
           device.failure.reason == 3U && (device.failure.sr1 & I2C_SR1_AF));
    nack_address = false;
    assert(initialize(&device));
    suppress_start = true;
    assert(!imu_device_read(&device, &sample) && i2c.CR1 == 0U);
    suppress_start = false;
    assert(initialize(&device));

    const unsigned starts_before_busy = starts;
    i2c.SR2 = I2C_SR2_BUSY;
    assert(!imu_device_read(&device, &sample) && i2c.CR1 == 0U && starts == starts_before_busy);
    assert(initialize(&device) && imu_device_read(&device, &sample));

    /* Stop clocking as soon as SDA releases, including on the ninth pulse. */
    const unsigned release_cases[] = {3U, 9U};
    for (unsigned i = 0; i < sizeof release_cases / sizeof release_cases[0]; ++i) {
        const unsigned edges_before = gpio_scl_low_writes;
        hold_sda = true;
        sda_release_after_pulses = release_cases[i];
        assert(initialize(&device) && !hold_sda);
        assert(gpio_scl_low_writes - edges_before == release_cases[i] + 1U);
    }

    /* Stuck SDA exhausts nine clocks and never enters the ES096 sequence. */
    unsigned edges_before = gpio_scl_low_writes;
    unsigned starts_before = starts;
    hold_sda = true;
    assert(!initialize(&device) && !device.ready && i2c.CR1 == 0U);
    assert(gpio_scl_low_writes - edges_before == 9U && starts == starts_before);

    /* Held-low SCL prevents both bus clear and peripheral transfers. */
    edges_before = gpio_scl_low_writes;
    hold_scl = true;
    begin = cycles;
    assert(!initialize(&device) && !device.ready && i2c.CR1 == 0U);
    assert(gpio_scl_low_writes == edges_before && starts == starts_before);
    assert(cycles - begin >= 250U * 64U && cycles - begin < 300U * 64U);
    hold_scl = hold_sda = false;
    assert(initialize(&device) && device.ready && imu_device_read(&device, &sample));

    /* A completed transfer remains valid if the task resumes after 10 ms. */
    const uint32_t saved_failure = device.failure.sequence;
    pause_after_dma_irq_us = 11000U;
    begin = cycles;
    assert(imu_device_read(&device, &sample) && sample.gyro_z == 7);
    assert(cycles - begin >= 10000U * 64U && device.failure.sequence == saved_failure);
    assert_dma_stopped();
    pause_after_dma_irq_us = 0U;

    /* DMA completion first observed after the cap still fails. */
    pause_before_dma_irq_us = 11000U;
    assert(!imu_device_read(&device, &sample) && !device.ready);
    assert(device.failure.stage == 10U && device.failure.reason == 2U &&
           device.failure.transfer_us >= 10000U);
    assert_dma_stopped();
    pause_before_dma_irq_us = 0U;
    assert(initialize(&device));

    /* A partial DMA transfer must never overwrite the published sample. */
    dma_error = true;
    registers[0x3B] = 0U;
    assert(!imu_device_read(&device, &sample) && !device.ready);
    assert(sample.accel_x == 16384 && device.failure.stage == 10U &&
           device.failure.reason == 3U && device.failure.detail == 0x80U);
    assert_dma_stopped();
    dma_error = false;
    assert(initialize(&device) && imu_device_read(&device, &sample) && sample.accel_x == 0);
    puts("IMU I2C1 setup, DMA receive, register data, deadlines and recovery passed");
    return 0;
}
