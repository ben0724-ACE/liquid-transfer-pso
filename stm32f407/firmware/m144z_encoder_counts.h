#define COUNT_REGISTER 0x3Cu

INLINE unsigned read_encoder_counts(uint32_t *counts)
{
    const uint32_t fault = BIT(8) | BIT(9) | BIT(10) | BIT(11) | BIT(14);
    const uint32_t btf = BIT(2);
    if (write_hiwonder(COUNT_REGISTER, 0, 0, 1) != PROBE_ACK)
        return 0;

    // Match the vendor's STOP after writing the register index.
    I2C3_CR1 |= BIT(10); // ACK, with POS clear.
    I2C3_CR1 |= BIT(8);  // START.
    uint32_t result = 0;
    uint32_t status = wait_i2c3_status(BIT(0) | fault);
    if (!(status & BIT(0)) || (status & fault))
        goto failed;
    I2C3_DR = (0x34u << 1) | 1u;
    status = wait_i2c3_status(BIT(1) | fault);
    if (!(status & BIT(1)) || (status & fault))
        goto failed;
    (void)I2C3_SR2;

    // The driver returns four signed, little-endian, 32-bit counters.
    for (unsigned index = 0; index < 13; ++index) {
        status = wait_i2c3_status(BIT(6) | fault); // RXNE.
        if (!(status & BIT(6)) || (status & fault))
            goto failed;
        result |= (I2C3_DR & 0xFFu) << (8u * (index % 4u));
        if (index % 4u == 3u) {
            counts[index / 4u] = result;
            result = 0;
        }
    }

    // Drain the last three bytes with the STM32F4 ACK/BTF/STOP sequence.
    status = wait_i2c3_status(btf | fault);
    if (!(status & btf) || (status & fault))
        goto failed;
    I2C3_CR1 &= ~BIT(10);
    result |= (I2C3_DR & 0xFFu) << 8;
    status = wait_i2c3_status(btf | fault);
    if (!(status & btf) || (status & fault))
        goto failed;
    I2C3_CR1 |= BIT(9);
    result |= (I2C3_DR & 0xFFu) << 16;
    result |= (I2C3_DR & 0xFFu) << 24;
    for (unsigned spins = 0; (I2C3_SR2 & BIT(1)) && spins < 40000u; ++spins) {}
    if (I2C3_SR2 & BIT(1))
        goto failed;
    counts[3] = result;
    return 1;

failed:
    if ((I2C3_CR1 & (BIT(8) | BIT(9))) == 0 && (I2C3_SR2 & BIT(0)))
        I2C3_CR1 |= BIT(9);
    return 0;
}

