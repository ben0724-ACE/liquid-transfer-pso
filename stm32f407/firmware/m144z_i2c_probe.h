#define RCC_APB1ENR REG32(0x40023840u)
#define GPIOA 0x40020000u
#define GPIOC 0x40020800u

#define I2C3_CR1   REG32(0x40005C00u)
#define I2C3_CR2   REG32(0x40005C04u)
#define I2C3_OAR1  REG32(0x40005C08u)
#define I2C3_DR    REG32(0x40005C10u)
#define I2C3_SR1   REG32(0x40005C14u)
#define I2C3_SR2   REG32(0x40005C18u)
#define I2C3_CCR   REG32(0x40005C1Cu)
#define I2C3_TRISE REG32(0x40005C20u)

enum probe_result { PROBE_ACK, PROBE_NACK, PROBE_BUS_ERROR };

INLINE void configure_i2c_pin(uint32_t port, unsigned pin)
{
    const unsigned shift = (pin - 8u) * 4u;
    const uint32_t af_high = port + 0x24u;
    REG32(port + 0x04u) |= BIT(pin); // Open drain.
    REG32(port + 0x08u) |= 1u << (pin * 2u);
    REG32(af_high) = (REG32(af_high) & ~(15u << shift)) | (4u << shift);
    set_mode(port, pin, 2u);
}

INLINE void configure_i2c3_pins(void)
{
    RCC_AHB1ENR |= BIT(0) | BIT(2);
    (void)RCC_AHB1ENR;
    configure_i2c_pin(GPIOA, 8); // JP2 PA8 = SCL.
    configure_i2c_pin(GPIOC, 9); // JP2 PC9 = SDA.
    RCC_APB1ENR |= BIT(23);
    (void)RCC_APB1ENR;
}

INLINE void reset_i2c3(void)
{
    I2C3_CR1 = BIT(15); // Reset the peripheral after any previous timeout.
    I2C3_CR1 = 0;
    I2C3_CR2 = 16u;     // PCLK1 is 16 MHz after reset.
    I2C3_OAR1 = BIT(14);
    I2C3_CCR = 80u;     // 16 MHz / (2 * 80) = 100 kHz.
    I2C3_TRISE = 17u;   // Standard-mode rise-time setting.
    I2C3_CR1 = BIT(0);
}

INLINE uint32_t wait_i2c3_status(uint32_t flags)
{
    for (unsigned attempts = 0; attempts < 40000u; ++attempts) {
        const uint32_t status = I2C3_SR1;
        if (status & flags)
            return status;
    }
    return 0;
}

INLINE enum probe_result write_hiwonder(uint8_t reg, uint32_t payload, unsigned count,
                                        unsigned send_register)
{
    const uint32_t errors = BIT(8) | BIT(9) | BIT(11) | BIT(14);
    const uint32_t nack = BIT(10);
    const uint32_t address_acked = BIT(1);

    reset_i2c3();
    if (I2C3_SR2 & BIT(1)) // BUSY
        return PROBE_BUS_ERROR;

    I2C3_CR1 |= BIT(8); // START
    const uint32_t start_status = wait_i2c3_status(BIT(0) | errors);
    if (!(start_status & BIT(0)) || (start_status & errors))
        return PROBE_BUS_ERROR;

    I2C3_DR = 0x34u << 1;
    uint32_t status = wait_i2c3_status(address_acked | nack | errors);
    const uint32_t master_status = I2C3_SR2; // SR1 then SR2 clears ADDR.
    uint32_t complete = address_acked;
    if (send_register && (status & address_acked) && !(status & (nack | errors))) {
        const uint32_t tx_empty = BIT(7);
        const uint32_t byte_transfer_finished = BIT(2);
        // Send the register index, then one byte per channel or setting.
        I2C3_DR = reg;
        complete = byte_transfer_finished;
        for (; count != 0; --count) {
            status = wait_i2c3_status(tx_empty | nack | errors);
            if (!(status & tx_empty) || (status & (nack | errors)))
                break;
            I2C3_DR = (uint8_t)payload;
            payload >>= 8;
        }
        if (count == 0)
            status = wait_i2c3_status(complete | nack | errors);
    }
    if (master_status & BIT(0))
        I2C3_CR1 |= BIT(9); // STOP if we still own the bus.
    // Leave the bus before the next transaction resets the peripheral.
    for (unsigned attempts = 0; (I2C3_SR2 & BIT(1)) && attempts < 40000u; ++attempts) {}
    if (I2C3_SR2 & BIT(1))
        return PROBE_BUS_ERROR;
    if (status & nack)
        I2C3_SR1 = ~nack;
    if (status & errors)
        return PROBE_BUS_ERROR;
    if (status & nack)
        return PROBE_NACK;
    return (status & complete) ? PROBE_ACK : PROBE_BUS_ERROR;
}

INLINE enum probe_result transfer_hiwonder(uint8_t reg, uint32_t payload, unsigned count)
{
    return write_hiwonder(reg, payload, count, count != 0);
}
