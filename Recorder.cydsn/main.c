
#include "project.h"
#include <stdio.h>

#define BUFFER_SIZE 16u
#define LINE_SIZE 160u
#define TICK_MS 100u
#define ADC_TIMEOUT 300u

typedef struct
{
    uint32 timeMs;
    int16 ch1;
    int16 ch2;
    uint16 periodMs;
} Sample;

Sample buffer[BUFFER_SIZE];

volatile uint32 timerTicks = 0u;

uint8 writePos = 0u;
uint8 readPos = 0u;
uint8 bufferCount = 0u;
uint8 periodTicks = 1u;

uint32 totalSamples = 0u;
uint32 missedSamples = 0u;
uint32 bufferOverflows = 0u;
uint32 adcErrors = 0u;
uint32 uartErrors = 0u;
uint32 invalidCommands = 0u;
uint32 formatErrors = 0u;

char txLine[LINE_SIZE];
uint16 txLength = 0u;
uint16 txPosition = 0u;

uint8 txState = 0u;
uint8 rowsLeft = 0u;
uint8 ledState = 0u;

CY_ISR(TimerHandler)
{
    (void)Timer_ReadStatusRegister();
    timerTicks++;
}

int16 ReadChannel(uint8 channel)
{
    uint16 i;
    int16 raw;

    AMux_Select(channel);
    CyDelayUs(30u);

    ADC_StartConvert();

    for (i = 0u; i < ADC_TIMEOUT; i++)
    {
        if (ADC_IsEndConversion(ADC_RETURN_STATUS) != 0u)
        {
            raw = ADC_GetResult16();
            ADC_StopConvert();

            return ADC_CountsTo_mVolts(raw);
        }

        CyDelayUs(5u);
    }

    ADC_StopConvert();
    adcErrors++;

    return -1;
}


void SaveSample(uint32 timeMs)
{
    Sample sample;

    sample.timeMs = timeMs;
    sample.periodMs = (uint16)(periodTicks * TICK_MS);

    sample.ch1 = ReadChannel(0u);
    sample.ch2 = ReadChannel(1u);

    totalSamples++;

    if (bufferCount >= BUFFER_SIZE)
    {
        bufferOverflows++;
        return;
    }

    buffer[writePos] = sample;

    writePos++;

    if (writePos >= BUFFER_SIZE)
        writePos = 0u;

    bufferCount++;

    ledState ^= 1u;
    LED1_Write(ledState);
}


void CheckCommands(uint32 *lastTick)
{
    uint8 command;
    uint8 interruptState;
    uint8 i;

    for (i = 0u; i < 16u; i++)
    {
        interruptState = CyEnterCriticalSection();

        if ((UART_errorStatus & (UART_RX_STS_PAR_ERROR |
                                 UART_RX_STS_STOP_ERROR |
                                 UART_RX_STS_BREAK |
                                 UART_RX_STS_OVERRUN)) != 0u ||
            UART_rxBufferOverflow != 0u)
        {
            uartErrors++;

            UART_ClearRxBuffer();
            UART_errorStatus = 0u;

            CyExitCriticalSection(interruptState);
            return;
        }

        if (UART_GetRxBufferSize() == 0u)
        {
            CyExitCriticalSection(interruptState);
            break;
        }

        command = UART_GetChar();

        CyExitCriticalSection(interruptState);

        if (command == '1')
        {
            periodTicks = 1u;
            *lastTick = timerTicks;
        }
        else if (command == '3')
        {
            periodTicks = 3u;
            *lastTick = timerTicks;
        }
        else if (command == '5')
        {
            periodTicks = 5u;
            *lastTick = timerTicks;
        }
        else if (command != '\r' &&
                 command != '\n' &&
                 command != ' ')
        {
            invalidCommands++;
        }
    }
}


void SendData(void)
{
    int length = 0;
    Sample sample;

    if (txPosition < txLength)
    {
        if (UART_GetTxBufferSize() < 4u)
        {
            UART_PutChar((uint8)txLine[txPosition]);
            txPosition++;
        }

        return;
    }

    txPosition = 0u;
    txLength = 0u;

    if (txState == 0u)
    {
        if (bufferCount < BUFFER_SIZE)
            return;

        rowsLeft = BUFFER_SIZE;
        txState = 1u;

        length = snprintf(
            txLine,
            LINE_SIZE,
            "time_ms,CH1_mV,CH2_mV,period_ms\r\n"
        );
    }
    else if (txState == 1u)
    {
        if (rowsLeft > 0u)
        {
            sample = buffer[readPos];

            readPos++;

            if (readPos >= BUFFER_SIZE)
                readPos = 0u;

            bufferCount--;
            rowsLeft--;

            length = snprintf(
                txLine,
                LINE_SIZE,
                "%lu,%d,%d,%u\r\n",
                (unsigned long)sample.timeMs,
                (int)sample.ch1,
                (int)sample.ch2,
                (unsigned int)sample.periodMs
            );
        }
        else
        {
            txState = 2u;

            length = snprintf(
                txLine,
                LINE_SIZE,
                "# total=%lu missed=%lu overflow=%lu adc=%lu uart=%lu badcmd=%lu fmt=%lu led=%lu blinks=%lu\r\n",
                (unsigned long)totalSamples,
                (unsigned long)missedSamples,
                (unsigned long)bufferOverflows,
                (unsigned long)adcErrors,
                (unsigned long)uartErrors,
                (unsigned long)invalidCommands,
                (unsigned long)formatErrors,
                (unsigned long)(totalSamples - bufferOverflows),
                (unsigned long)((totalSamples - bufferOverflows) / 2u)
            );
        }
    }
    else
    {
        txState = 0u;
        return;
    }

    if (length > 0 && length < (int)LINE_SIZE)
    {
        txLength = (uint16)length;
    }
    else
    {
        formatErrors++;

        txLine[0] = 'E';
        txLine[1] = 'R';
        txLine[2] = 'R';
        txLine[3] = '\r';
        txLine[4] = '\n';

        txLength = 5u;
    }
}


int main(void)
{
    uint32 now;
    uint32 lastTick = 0u;
    uint32 elapsed;
    uint32 steps;

    LED1_Write(0u);

    AMux_Start();
    ADC_Start();
    UART_Start();

    CyDelayUs(50u);

    Isr_StartEx(TimerHandler);

    CyGlobalIntEnable;
    Timer_Start();

    for (;;)
    {
        now = timerTicks;
        elapsed = (uint32)(now - lastTick);

        if (elapsed >= periodTicks)
        {
            steps = elapsed / periodTicks;

            if (steps > 1u)
                missedSamples += steps - 1u;

            lastTick += steps * periodTicks;
            SaveSample(lastTick * TICK_MS);
            
        }

        CheckCommands(&lastTick);
        SendData();
    }
}
