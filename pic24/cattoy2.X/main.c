#define FCY 2000000UL

#include "mcc_generated_files/system.h"
#include "mcc_generated_files/adc1.h"
#include "mcc_generated_files/spi1.h"
#include "mcc_generated_files/pin_manager.h"

#include <stdint.h>
#include <stdbool.h>
#include <libpic30.h>
// ========================================
// Joystick configuration
// ========================================

#define X_CENTER 2116
#define Y_CENTER 2056
#define SPI_TIMEOUT 2000U
#define ADC_MIN 0
#define ADC_MAX 4095
#define DEAD_ZONE 200

// ========================================
// NRF24L01+ configuration
// ========================================

#define NRF_RF_CH       0x05
#define NRF_STATUS      0x07
#define NRF_R_REGISTER  0x00
#define NRF_W_REGISTER  0x20


// ========================================
// Debug variables
// ========================================
volatile uint8_t spi_error = 0;

volatile uint32_t spi_tx_timeouts = 0;
volatile uint32_t spi_rx_timeouts = 0;
volatile uint32_t spi_overflows = 0;

volatile uint8_t spi_debug_stage = 0;
volatile uint16_t joystickX = 0;
volatile uint16_t joystickY = 0;
volatile uint32_t adc_timeout_count = 0;
volatile uint8_t adc_error = 0;
volatile int16_t steering = 0;
volatile int16_t throttle = 0;

volatile uint8_t nrf_status = 0;
volatile uint8_t nrf_channel_before = 0;
volatile uint8_t nrf_channel_after = 0;
volatile uint8_t nrf_test_passed = 0;

volatile uint32_t packets_sent = 0;
volatile uint32_t packets_failed = 0;

volatile uint8_t sequence = 0;
volatile uint8_t tx_status = 0;

static const uint8_t radioAddress[5] = {
    'C', 'A', 'T', '0', '1'
};
volatile uint32_t radio_recoveries = 0;
volatile uint16_t consecutive_failures = 0;

volatile uint32_t packets_max_rt = 0;
volatile uint32_t packets_timeout = 0;

volatile uint8_t last_failure_status = 0;
volatile uint8_t debug_stage = 0;
volatile uint32_t loop_counter = 0;
// ========================================
// Joystick functions
// ========================================

uint16_t Joystick_Read(ADC1_CHANNEL channel)
{
    ADC1_ChannelSelect(channel);

    ADC1_SoftwareTriggerEnable();

    for (volatile uint16_t i = 0; i < 100; i++)
    {
        __asm__ volatile("nop");
    }

    ADC1_SoftwareTriggerDisable();

    uint16_t timeout = 0;

    while (!ADC1_IsConversionComplete(channel))
    {
        if (++timeout >= 1000)
        {
            adc_timeout_count++;
            adc_error = 1;

            return (channel == channel_AN0)
                   ? X_CENTER : Y_CENTER;
        }
    }

    return ADC1_ConversionResultGet(channel);
}

int16_t Joystick_Normalize(uint16_t raw, int16_t center)
{
    int32_t delta = (int32_t)raw - center;

    if (delta > DEAD_ZONE)
    {
        return (delta - DEAD_ZONE) * 100 /
               (ADC_MAX - center - DEAD_ZONE);
    }

    if (delta < -DEAD_ZONE)
    {
        return (delta + DEAD_ZONE) * 100 /
               (center - ADC_MIN - DEAD_ZONE);
    }

    return 0;
}

void Joystick_Update(void)
{
    adc_error = 0;

    joystickX = Joystick_Read(channel_AN0);
    joystickY = Joystick_Read(channel_AN1);

    if (adc_error)
    {
        steering = 0;
        throttle = 0;
        return;
    }

    steering = Joystick_Normalize(joystickX, X_CENTER);
    throttle = -Joystick_Normalize(joystickY, Y_CENTER);
}

// ========================================
// NRF24L01+ SPI functions
// ========================================

uint8_t NRF_Transfer(uint8_t data)
{
    uint16_t timeout = 0;

    if (spi_error)
    {
        return 0xFF;
    }

    // Check receive overflow
    if (SPI1STATLbits.SPIROV)
    {
        spi_overflows++;
        spi_error = 1;
        return 0xFF;
    }

    // Wait for transmit buffer
    spi_debug_stage = 1;

    while (SPI1STATLbits.SPITBF)
    {
        if (++timeout >= SPI_TIMEOUT)
        {
            spi_tx_timeouts++;
            spi_error = 1;
            return 0xFF;
        }
    }

    // Transmit byte
    SPI1BUFL = data;

    timeout = 0;

    // Wait for received byte
    spi_debug_stage = 2;

    while (SPI1STATLbits.SPIRBE)
    {
        if (++timeout >= SPI_TIMEOUT)
        {
            spi_rx_timeouts++;
            spi_error = 1;
            return 0xFF;
        }
    }

    uint8_t received = (uint8_t)SPI1BUFL;

    spi_debug_stage = 0;

    return received;
}

uint8_t NRF_ReadRegister(uint8_t reg)
{
    NRF_CSN_SetLow();

    nrf_status = NRF_Transfer(
        NRF_R_REGISTER | (reg & 0x1F)
    );

    uint8_t value = NRF_Transfer(0xFF);

    NRF_CSN_SetHigh();

    return value;
}

void NRF_WriteRegister(uint8_t reg, uint8_t value)
{
    NRF_CSN_SetLow();

    nrf_status = NRF_Transfer(
        NRF_W_REGISTER | (reg & 0x1F)
    );

    NRF_Transfer(value);

    NRF_CSN_SetHigh();
}

// ========================================
// NRF24L01+ hardware test
// ========================================

void NRF_Test(void)
{
    NRF_CE_SetLow();
    NRF_CSN_SetHigh();

    nrf_test_passed = 0;

    // Allow radio power to stabilize
    for (volatile uint32_t i = 0; i < 100000; i++)
    {
        __asm__ volatile("nop");
    }

    // Read original RF channel
    nrf_channel_before = NRF_ReadRegister(NRF_RF_CH);

    // Verify that we can change the channel
    NRF_WriteRegister(NRF_RF_CH, 40);

    if (NRF_ReadRegister(NRF_RF_CH) != 40)
    {
        return;
    }

    // Set final RF channel to 76
    NRF_WriteRegister(NRF_RF_CH, 76);

    nrf_channel_after = NRF_ReadRegister(NRF_RF_CH);

    if (nrf_channel_after == 76)
    {
        nrf_test_passed = 1;
    }
}

// ========================================
// Main program
// ========================================

void NRF_Command(uint8_t command)
{
    NRF_CSN_SetLow();
    NRF_Transfer(command);
    NRF_CSN_SetHigh();
}

void NRF_WriteBuffer(uint8_t reg,
                     const uint8_t *data,
                     uint8_t length)
{
    NRF_CSN_SetLow();

    NRF_Transfer(0x20 | (reg & 0x1F));

    for (uint8_t i = 0; i < length; i++)
    {
        NRF_Transfer(data[i]);
    }

    NRF_CSN_SetHigh();
}

void NRF_TX_Init(void)
{
    NRF_CE_SetLow();
    NRF_CSN_SetHigh();

    __delay_ms(100);

    // Power down during configuration
    NRF_WriteRegister(0x00, 0x0C);

    // Enable auto acknowledgment on pipe 0
    NRF_WriteRegister(0x01, 0x01);

    // Enable pipe 0
    NRF_WriteRegister(0x02, 0x01);

    // Five-byte address
    NRF_WriteRegister(0x03, 0x03);

    // 500 us retry delay, 5 retries
    NRF_WriteRegister(0x04, 0x15);

    // RF channel 76
    NRF_WriteRegister(0x05, 76);

    // 1 Mbps, maximum RF power
    NRF_WriteRegister(0x06, 0x06);

    // Configure addresses
    NRF_WriteBuffer(0x10, radioAddress, 5);
    NRF_WriteBuffer(0x0A, radioAddress, 5);

    // Fixed three-byte payload
    NRF_WriteRegister(0x11, 3);

    // Disable dynamic payloads
    NRF_WriteRegister(0x1C, 0x00);
    NRF_WriteRegister(0x1D, 0x00);

    // Clear interrupt flags
    NRF_WriteRegister(0x07, 0x70);

    // Clear FIFOs
    NRF_Command(0xE1);
    NRF_Command(0xE2);

    // Power up in transmitter mode
    // Enable 16-bit CRC
    NRF_WriteRegister(0x00, 0x0E);

    __delay_ms(5);
}

bool NRF_SendPacket(int8_t steer, int8_t drive)
{
    NRF_CE_SetLow();

    NRF_WriteRegister(0x07, 0x70);
    NRF_Command(0xE1);

    NRF_CSN_SetLow();

    NRF_Transfer(0xA0);
    NRF_Transfer((uint8_t)steer);
    NRF_Transfer((uint8_t)drive);
    NRF_Transfer(sequence++);

    NRF_CSN_SetHigh();

    NRF_CE_SetHigh();
    __delay_us(20);
    NRF_CE_SetLow();

    for (uint16_t i = 0; i < 100; i++)
    {
        tx_status = NRF_ReadRegister(0x07);

        // Detect obviously invalid SPI response
        if (tx_status == 0xFF)
        {
            last_failure_status = tx_status;
            packets_timeout++;
            return false;
        }

        // Successfully acknowledged
        if (tx_status & 0x20)
        {
            NRF_WriteRegister(0x07, 0x20);
            return true;
        }

        // Maximum retries reached
        if (tx_status & 0x10)
        {
            packets_max_rt++;
            last_failure_status = tx_status;

            NRF_WriteRegister(0x07, 0x10);
            NRF_Command(0xE1);

            return false;
        }

        __delay_us(100);
    }

    // Transmission timeout
    packets_timeout++;
    last_failure_status = tx_status;

    NRF_Command(0xE1);
    NRF_WriteRegister(0x07, 0x70);

    return false;
}
void SPI_Recover(void)
{
    NRF_CE_SetLow();
    NRF_CSN_SetHigh();

    // Disable SPI peripheral
    SPI1CON1Lbits.SPIEN = 0;

    // Clear overflow
    SPI1STATLbits.SPIROV = 0;

    // Reinitialize using MCC configuration
    SPI1_Initialize();

    spi_error = 0;
    spi_debug_stage = 0;

    // Restore wireless radio configuration
    NRF_TX_Init();
}
int main(void)
{
    SYSTEM_Initialize();

    ADC1_Enable();

    NRF_Test();

    while (!nrf_test_passed || spi_error)
    {
        __delay_ms(500);

        if (spi_error)
        {
            SPI_Recover();
        }

        NRF_Test();
    }

    NRF_TX_Init();

    while (1)
    {
        loop_counter++;

        // Recover from SPI errors
        if (spi_error)
        {
            debug_stage = 5;

            SPI_Recover();

            radio_recoveries++;

            consecutive_failures = 0;

            continue;
        }

        // Read joystick
        debug_stage = 1;

        Joystick_Update();

        // Transmit joystick commands
        debug_stage = 2;

        if (NRF_SendPacket(
            (int8_t)steering,
            (int8_t)throttle) && !spi_error)
        {
            packets_sent++;
            consecutive_failures = 0;
        }
        else
        {
            packets_failed++;
            consecutive_failures++;

            if (consecutive_failures >= 10 &&
                !spi_error)
            {
                debug_stage = 4;

                NRF_TX_Init();

                radio_recoveries++;
                consecutive_failures = 0;
            }
        }

        debug_stage = 3;

        __delay_ms(20);
    }

    return 0;
}