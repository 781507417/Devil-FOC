#ifndef MOTOR_TRANSPORT_H
#define MOTOR_TRANSPORT_H
#include <stdbool.h>
#include <stdint.h>
#ifndef MOTOR_USB_WINUSB
#define MOTOR_USB_WINUSB 0
#endif
#define MOTOR_TRANSPORT_BATCH_SIZE 512U
#define MOTOR_TRANSPORT_MESSAGE_SIZE 384U
typedef struct {
    uint8_t backend, flags;
    uint32_t rx_bytes, tx_completed_bytes, rx_overflow_bytes;
    uint32_t control_rejected, telemetry_dropped;
    uint16_t queue_high_water, queue_depth;
    uint32_t completed_batches, usb_reset_count;
} motor_transport_stats_t;
/* Command task only: copies whole frames into bounded priority queues. */
bool motor_transport_enqueue(const uint8_t *data,uint16_t length,bool telemetry);
bool motor_transport_control_space(void);
void motor_transport_service(void);
void motor_transport_snapshot(motor_transport_stats_t *out);
/* USB ISR notifications. No parsing, copying of TX buffers or motor commands. */
void motor_transport_reset(void);
/* Publish true completion, including final ZLP, with the submit token. Reset
 * invalidates active tokens; a completion published before reset is retired once. */
void motor_transport_complete(uint32_t token);
void motor_transport_wake(void);
void motor_transport_note_rx(uint32_t bytes);
/* ISR ring loss and task recovery loss; updates are IRQ protected. */
void motor_transport_note_overflow(uint32_t bytes);
/* Platform port: retain buffer through token completion or hardware reset. */
bool motor_usb_configured(void);
bool motor_usb_busy(void);
bool motor_usb_submit(uint8_t *data,uint16_t length,uint32_t token);
/* USB class callback to port: publish the token captured by accepted submit. */
void motor_usb_complete(void);
#endif
