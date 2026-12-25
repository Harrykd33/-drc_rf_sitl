// The hardware UART1 lane is separate from the loopback MSP socket on 5761.
extern bool sitl_frsky_receiver(void);
extern bool sitl_host_serial_active(void);
extern void sitl_host_serial_output(uint8_t byte);
