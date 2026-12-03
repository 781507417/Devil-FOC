
#include "motor_devices.h"
#include "board_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
uint32_t test_ipsr;
static int selected,wire_frames,fail_next,parity_bad,sensor_bad,frame_bad,readback_bad;
static int stuck_low,stuck_high,fail_frame,diagnostic_parity_bad;
static uint16_t pending[9],driver_regs[4],driver2_regs[4],encoder_raw=8192;
static uint16_t encoder2_raw=1024,diagnostic=0x180;
static GPIO_TypeDef gpio;
static uint16_t with_parity(uint16_t word) {
 unsigned b,count=0;
 for(b=0;b<15;b++) count+=(word>>b)&1U;
 return word | (uint16_t)((count&1U)<<15);
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState state) {
 (void)port;
 assert(pin==1 || pin==2 || pin==4 || pin==8);
 if(state==GPIO_PIN_RESET) { assert(selected==0); selected=pin; }
 else if(selected==pin) selected=0;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *spi,uint8_t *tx,uint8_t *rx,uint16_t len,uint32_t timeout) {
 uint16_t word=*(uint16_t *)tx,address;
 (void)spi; (void)timeout;
 assert(selected); assert(len==1); wire_frames++;
 if(fail_next || wire_frames==fail_frame) { fail_next=0; return HAL_TIMEOUT; }
 if(stuck_low || stuck_high) { *(uint16_t *)rx=stuck_low?0:0xffff; return HAL_OK; }
 *(uint16_t *)rx=pending[selected];
 if(selected==1 || selected==4) {
  assert(with_parity(word&0x7fff)==word);
  address=word&0x3fff;
  pending[selected]=0;
  if(address==0x3ffc) pending[selected]=with_parity(diagnostic)^(diagnostic_parity_bad?0x8000:0);
  if(address==0x3fff) pending[selected]=with_parity((selected==1?encoder_raw:encoder2_raw)|(sensor_bad?0x4000:0))^(parity_bad?0x8000:0);
  if(address==1) { pending[selected]=with_parity(4); sensor_bad=0; }
 } else {
  uint16_t *regs=selected==2?driver_regs:driver2_regs;
  address=(word>>11)&15;
  assert(address<4);
  if(word&0x8000) {
   pending[selected]=(uint16_t)((address<<11)|regs[address]);
   if(readback_bad && address==2) pending[selected]^=1;
  } else {
   assert(address>=2);
   regs[address]=word&0x7ff;
   pending[selected]=regs[0];
  }
  if(frame_bad) pending[selected]|=0x8000;
 }
 return HAL_OK;
}
int main(void) {
 SPI_HandleTypeDef spi={{SPI_MODE_MASTER,SPI_DIRECTION_2LINES,SPI_DATASIZE_16BIT,SPI_POLARITY_LOW,SPI_PHASE_2EDGE,SPI_FIRSTBIT_MSB}};
 motor_encoder_t encoder;
 motor_encoder_t encoder2;
 motor_driver_t driver;
 motor_driver_t driver2;
 float angle=-1.0f;
 int saved;
 assert(motor_encoder_init(&encoder,&spi,&gpio,1));
 assert(motor_driver_init(&driver,&spi,&gpio,2));
 assert(motor_encoder_read(&encoder,&angle));
 assert(fabsf(angle-3.14159265f)<0.000001f);
 assert(encoder.last_raw_angle==8192 && encoder.transfer_count==3);
 assert(encoder.diagnostic_flags==0x180);
 /* Zero angle is valid; a stuck-low line is not, despite correct parity. */
 encoder_raw=0;
 assert(motor_encoder_read(&encoder,&angle) && angle==0.0f);
 stuck_low=1; angle=123;
 assert(!motor_encoder_read(&encoder,&angle) && angle==123 && !selected);
 assert(encoder.last_status==MOTOR_DEVICE_DIAGNOSTIC_ERROR);
 stuck_low=0; stuck_high=1;
 assert(!motor_encoder_read(&encoder,&angle) && angle==123 && !selected);
 stuck_high=0;
 for(unsigned bit=8;bit<=11;++bit) {
  diagnostic=bit==8?0x80:(uint16_t)(0x180|(1U<<bit));
  assert(!motor_encoder_read(&encoder,&angle) && angle==123);
  assert(encoder.last_status==MOTOR_DEVICE_DIAGNOSTIC_ERROR);
 }
 diagnostic=0x180; diagnostic_parity_bad=1;
 assert(!motor_encoder_read(&encoder,&angle) && angle==123);
 assert(encoder.last_status==MOTOR_DEVICE_PARITY_ERROR);
 diagnostic_parity_bad=0; encoder_raw=8192;
 parity_bad=1; angle=123;
 assert(!motor_encoder_read(&encoder,&angle) && angle==123);
 assert(encoder.last_status==MOTOR_DEVICE_PARITY_ERROR);
 parity_bad=0; sensor_bad=1;
 assert(!motor_encoder_read(&encoder,&angle) && angle==123);
 assert(encoder.last_status==MOTOR_DEVICE_SENSOR_ERROR && encoder.sensor_error_flags==4);
 assert(motor_encoder_read(&encoder,&angle));
 fail_next=1; saved=wire_frames;
 assert(!motor_encoder_read(&encoder,&angle));
 assert(encoder.last_status==MOTOR_DEVICE_SPI_ERROR && !selected && wire_frames==saved+1);
 test_ipsr=15; saved=wire_frames;
 assert(!motor_encoder_read(&encoder,&angle) && wire_frames==saved);
 test_ipsr=0;
 assert(motor_driver_configure(&driver));
 assert(motor_encoder_init(&encoder2,&spi,&gpio,4));
 assert(motor_driver_init(&driver2,&spi,&gpio,8));
 assert(motor_driver_configure(&driver2));
 for(unsigned n=0;n<100;++n) {
  assert(motor_encoder_read(&encoder,&angle));
  assert(fabsf(angle-3.14159265f)<0.000001f);
  assert(motor_driver_status(&driver2));
  assert(motor_encoder_read(&encoder2,&angle));
  assert(fabsf(angle-0.39269908f)<0.000001f);
  assert(motor_driver_status(&driver));
  assert(!selected);
 }
 /* Abort any of the three frames; the next CS has an independent pipeline
  * and the failed sensor resynchronizes by discarding its first response. */
 for(unsigned frame=1;frame<=3;++frame) {
  fail_frame=wire_frames+(int)frame; angle=123;
  assert(!motor_encoder_read(&encoder,&angle) && angle==123 && !selected);
  fail_frame=0;
  assert(motor_encoder_read(&encoder2,&angle));
  assert(fabsf(angle-0.39269908f)<0.000001f);
  assert(motor_encoder_read(&encoder,&angle));
  assert(fabsf(angle-3.14159265f)<0.000001f);
 }
 assert(driver.configured && !driver.fault_present);
 assert(driver_regs[2]==0x110);
 assert(driver_regs[3]==(BOARD_CURRENT_GAIN==80U ? 12U : 4U));
 assert(driver.control1==0x110 && driver.control2==driver_regs[3]);
 driver_regs[0]=1;
 assert(!motor_driver_status(&driver) && driver.status1==1 && driver.fault_present);
 driver_regs[0]=0; driver_regs[1]=0x80;
 assert(!motor_driver_status(&driver) && driver.status2==0x80);
 driver_regs[1]=0x400;
 assert(motor_driver_status(&driver));
 frame_bad=1;
 assert(!motor_driver_status(&driver) && driver.last_status==MOTOR_DEVICE_FRAME_ERROR);
 frame_bad=0; driver_regs[1]=0; readback_bad=1;
 assert(!motor_driver_configure(&driver) && !driver.configured);
 assert(driver.last_status==MOTOR_DEVICE_VERIFY_ERROR);
 readback_bad=0; fail_next=1;
 assert(!motor_driver_configure(&driver) && !selected);
 assert(driver.last_status==MOTOR_DEVICE_SPI_ERROR);
 assert(motor_driver_configure(&driver));
 test_ipsr=16; saved=wire_frames;
 assert(!motor_driver_status(&driver) && wire_frames==saved);
 assert(!motor_driver_configure(&driver) && wire_frames==saved);
 test_ipsr=0;
 spi.Init.DataSize=8;
 assert(!motor_encoder_init(&encoder,&spi,&gpio,1));
 assert(!motor_driver_init(&driver,&spi,&gpio,2));
 puts("PASS: two encoders and two drivers on shared SPI, per-CS pipelines, diagnostics, zero angle vs stuck MISO, every-frame timeout recovery, parity, ISR rejection and gain readback.");
 return 0;
}
