
## 3. System I/O Mapping

The efficient operation of the passive sonar detection system relies on a precise mapping of analog and digital I/O resources on the STM32H7 microcontroller. This section details the assignments for Analog-to-Digital Converters (ADCs), Direct Memory Access (DMA) streams, Universal Asynchronous Receiver-Transmitter (UART) for debugging, and Timer (TIM) for ADC triggering. These configurations ensure synchronized data acquisition and reliable communication within the embedded system.

| Peripheral | Assignment | Description |
| :--- | :--- | :--- |
| **ADC Channels** | | |
| Hydrophone 0 | ADC1_IN0 (GPIOA Pin 0) | Analog input for the first hydrophone signal. |
| Hydrophone 1 | ADC2_IN1 (GPIOA Pin 1) | Analog input for the second hydrophone signal. |
| Hydrophone 2 | ADC3_IN2 (GPIOA Pin 2) | Analog input for the third hydrophone signal. |
| **DMA Streams** | | |
| ADC1 DMA | DMA1_Stream0 (DMA_REQUEST_ADC1) | Transfers data from ADC1 to `adc_buffer_h0`. |
| ADC2 DMA | DMA1_Stream1 (DMA_REQUEST_ADC2) | Transfers data from ADC2 to `adc_buffer_h1`. |
| ADC3 DMA | DMA2_Stream0 (DMA_REQUEST_ADC3) | Transfers data from ADC3 to `adc_buffer_h2`. |
| **UART Debug** | | |
| UART4 TX/RX | GPIOD Pin 0 (TX), GPIOD Pin 1 (RX) | Used for transmitting debug information, including estimated source position. |
| **Timer Trigger** | | |
| TIM2 TRGO | TIM2 (Update Event) | Provides a synchronized trigger signal for all three ADCs at 100 kHz. |
