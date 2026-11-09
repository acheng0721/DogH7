#include "main.h"
#include "spi.h"
#include "w5500_udp.h"
#include "motor_network_config.h"
#include "udp_echo_demo.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Actual application state and functions, extracted by run_host_tests.py. */
#include "motor_control_under_test.inc"

SPI_HandleTypeDef hspi1;
#define TEST_RING_SIZE 16384U
static uint8_t common[64], sockets[8][64];
static uint8_t rx_memory[TEST_RING_SIZE], tx_memory[TEST_RING_SIZE];
static uint8_t last_tx[W5500_UDP_MAX_PAYLOAD + 1U];
static uint16_t last_tx_length, released_rx, released_tx;
static uint32_t tick, transfers, spi_tick_every, spi_tick_count;
static int selected, reset_low, spi_fail, hold_command, complete_send;
static int spi_latched, persistent_spi_fail, drop_ip_write;
static uint32_t spi_recoveries;
static uint8_t hardware_version = 4, hardware_link = 1;
static const W5500_Endpoint_t pc = {{192,168,10,100},5001};

uint32_t HAL_GetTick(void) { return tick; }
static uint16_t get16(uint16_t address)
{
  return (uint16_t)(((uint16_t)sockets[0][address] << 8) | sockets[0][address+1]);
}
static void set16(uint16_t address, uint16_t value)
{
  sockets[0][address]=(uint8_t)(value>>8); sockets[0][address+1]=(uint8_t)value;
}
void HAL_GPIO_WritePin(int port, int pin, GPIO_PinState value)
{
  assert(port == 1);
  if (pin == W5500_CS_Pin) selected = (value == GPIO_PIN_RESET);
  else if (pin == W5500_RST_Pin)
  {
    reset_low=(value==GPIO_PIN_RESET);
    if (reset_low)
    {
      memset(common,0,sizeof(common)); memset(sockets,0,sizeof(sockets));
      memset(rx_memory,0,sizeof(rx_memory)); memset(tx_memory,0,sizeof(tx_memory));
      common[0x39]=hardware_version; common[0x2e]=hardware_link;
      released_rx=released_tx=0; set16(0x20,TEST_RING_SIZE);
    }
  }
  else assert(0);
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *handle,
    const uint8_t *tx, uint8_t *rx, uint16_t size, uint32_t timeout)
{
  assert(handle==&hspi1 && selected && !reset_low && size>=4 && size<=131 && timeout>0 && timeout<=2);
  transfers++;
  if (spi_tick_every && ++spi_tick_count >= spi_tick_every)
  { tick++; spi_tick_count=0; }
  if (spi_fail) { spi_fail=0; spi_latched=1; return HAL_ERROR; }
  if (spi_latched || persistent_spi_fail) return HAL_ERROR;
  uint16_t address=(uint16_t)(((uint16_t)tx[0]<<8)|tx[1]);
  uint8_t block=tx[2]>>3; int write=(tx[2]&4)!=0;
  assert((tx[2]&3)==0); /* VDM, with correct BSB and read/write bits. */
  memset(rx,0,size);
  for (unsigned i=3; i<size; i++)
  {
    uint8_t *byte;
    if (block==0) { assert(address<sizeof(common)); byte=&common[address]; }
    else if (block==2) byte=&tx_memory[address%TEST_RING_SIZE];
    else if (block==3) byte=&rx_memory[address%TEST_RING_SIZE];
    else { assert((block%4)==1 && address<64); byte=&sockets[block/4][address]; }
    if (write)
    {
      if (block==0 && address==15 && drop_ip_write)
      { drop_ip_write=0; address++; continue; }
      if (block==1 && address==2) *byte &= (uint8_t)~tx[i]; /* W1C */
      else *byte=tx[i];
    }
    else rx[i]=*byte;
    address++;
  }
  if (write && block==1 && tx[0]==0 && tx[1]==1)
  {
    if (tx[3]==1) sockets[0][3]=0x22; /* OPEN UDP */
    else if (tx[3]==0x10) /* CLOSE socket; retain common registers and PHY. */
    {
      sockets[0][3]=sockets[0][2]=0;
      set16(0x24,0); set16(0x28,0); set16(0x26,0);
      released_rx=released_tx=0; set16(0x20,TEST_RING_SIZE);
    }
    else if (tx[3]==0x40)
    {
      uint16_t consumed=(uint16_t)(get16(0x28)-released_rx);
      assert(consumed<=get16(0x26)); set16(0x26,(uint16_t)(get16(0x26)-consumed));
      released_rx=get16(0x28);
    }
    else if (tx[3]==0x20)
    {
      last_tx_length=(uint16_t)(get16(0x24)-released_tx);
      assert(last_tx_length<=sizeof(last_tx));
      for (unsigned i=0;i<last_tx_length;i++) last_tx[i]=tx_memory[(released_tx+i)%TEST_RING_SIZE];
      released_tx=get16(0x24);
      if (complete_send) sockets[0][2]|=0x10;
    }
    else assert(0);
    if (!hold_command) sockets[0][1]=0;
  }
  return HAL_OK;
}

HAL_StatusTypeDef SPI1_Recover(void)
{
  assert(!selected && !reset_low);
  spi_recoveries++;
  spi_latched=0;
  return HAL_OK;
}

uint32_t HAL_SPI_GetError(const SPI_HandleTypeDef *handle)
{
  assert(handle==&hspi1);
  return 0x20U;
}

static void boot_at(uint32_t start)
{
  selected=spi_fail=hold_command=0; complete_send=1;
  spi_latched=persistent_spi_fail=drop_ip_write=0; spi_recoveries=0;
  spi_tick_every=spi_tick_count=0;
  hardware_version=4; hardware_link=1; last_tx_length=0;
  memset(&w5500_diagnostics,0,sizeof(w5500_diagnostics));
  tick=start; W5500_UDP_Init(tick); assert(reset_low && !W5500_UDP_IsReady());
  tick=start+1; W5500_UDP_Poll(tick); assert(reset_low);
  tick=start+2; W5500_UDP_Poll(tick); assert(!reset_low);
  tick=start+52; W5500_UDP_Poll(tick);
  tick=start+53; W5500_UDP_Poll(tick);
  tick=start+152; W5500_UDP_Poll(tick); assert(W5500_UDP_IsReady());
  const uint8_t ip[]=MOTOR_NET_IP, mask[]=MOTOR_NET_SUBNET, mac[]=MOTOR_NET_MAC;
  assert(!memcmp(common+15,ip,4) && !memcmp(common+5,mask,4) && !memcmp(common+9,mac,6));
  assert(get16(4)==5000 && sockets[0][0]==2 && sockets[0][30]==16 && sockets[0][31]==16);
  for (unsigned i=1;i<8;i++) assert(sockets[i][30]==0 && sockets[i][31]==0);
}

static void finish_recovery(void)
{
  for (unsigned i=0; i<350 && !W5500_UDP_IsReady(); i++) W5500_UDP_Poll(++tick);
  assert(W5500_UDP_IsReady() && !reset_low);
}
static void enqueue(const uint8_t *data, uint16_t length, const W5500_Endpoint_t *peer)
{
  uint16_t available=get16(0x26);
  assert((unsigned)available+length+8<=TEST_RING_SIZE);
  uint16_t pointer=(uint16_t)(get16(0x28)+available);
  uint8_t header[8]; memcpy(header,peer->ip,4);
  header[4]=(uint8_t)(peer->port>>8); header[5]=(uint8_t)peer->port;
  header[6]=(uint8_t)(length>>8); header[7]=(uint8_t)length;
  for (unsigned i=0;i<8;i++) rx_memory[(pointer+i)%TEST_RING_SIZE]=header[i];
  for (unsigned i=0;i<length;i++) rx_memory[(pointer+8+i)%TEST_RING_SIZE]=data[i];
  set16(0x26,(uint16_t)(available+length+8));
}
static void command(const char *text)
{
  enqueue((const uint8_t *)text,(uint16_t)strlen(text),&pc);
  tick++; Motorevo_ServiceNetwork(tick);
}
static void reset_application(void)
{
  network_peer_valid=0; network_last_command_tick=0; network_next_feedback_report_tick=0;
  network_valid_command_count=network_invalid_command_count=network_startup_drop_count=0;
  network_velocity_timeout_count=network_feedback_tx_count=0;
  motor_startup_complete=1;
  for (unsigned i=0;i<2;i++)
  {
    MotorState_t *m=&motor_states[i]; m->feedback_seen=0; m->velocity_mode=0;
    m->velocity_command_rad_s=0; m->target_position_deg=0;
    m->target_position_rad=0; m->command_position_rad=0;
  }
}
static float native_position(const uint8_t frame[8])
{
  return Motorevo_UnmapU16((uint16_t)(((uint16_t)frame[0]<<8)|frame[1]),-12.5f,12.5f);
}
static float native_velocity(const uint8_t frame[8])
{
  return Motorevo_UnmapU12((uint16_t)(((uint16_t)frame[2]<<4)|(frame[3]>>4)),-10,10);
}
static void feedback(unsigned index, float degrees, float velocity)
{
  uint16_t p=Motorevo_MapU16(degrees*MOTOR_DEG_TO_RAD,-12.5f,12.5f);
  uint16_t v=Motorevo_MapU12(velocity,-10,10);
  uint8_t bytes[8]={(uint8_t)(p>>8),(uint8_t)p,(uint8_t)(v>>4),(uint8_t)(v<<4),0,65,0,1};
  FDCAN_RxHeaderTypeDef header={FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,FDCAN_DLC_BYTES_8,index+1};
  Motorevo_ProcessFeedbackFrame(&header,bytes);
}

int main(void)
{
  boot_at(0); uint8_t buffer[W5500_UDP_MAX_PAYLOAD + 1U]; uint16_t length; W5500_Endpoint_t peer;
  /* Read a datagram spanning RX buffer and 16-bit pointer wrap. */
  set16(0x28,65530); released_rx=65530;
  enqueue((const uint8_t *)"VA0.3B0.3E",10,&pc);
  assert(W5500_UDP_Receive(buffer,64,&length,&peer)==1 && length==10);
  assert(!memcmp(buffer,"VA0.3B0.3E",10) && peer.port==5001 && !memcmp(peer.ip,pc.ip,4));
  assert(get16(0x28)==12 && get16(0x26)==0 && !selected);
  uint8_t oversized[200]; memset(oversized,'X',sizeof(oversized));
  enqueue(oversized,sizeof(oversized),&pc); enqueue((const uint8_t *)"LA10B20E",8,&pc);
  assert(W5500_UDP_Receive(buffer,64,&length,&peer)==-1);
  assert(w5500_diagnostics.rx_dropped_count==1);
  assert(W5500_UDP_Receive(buffer,64,&length,&peer)==1 && length==8);
  assert(!memcmp(buffer,"LA10B20E",8));
  /* Zero-length datagrams do not break framing of the next packet. */
  enqueue(buffer,0,&pc); assert(W5500_UDP_Receive(buffer,64,&length,&peer)==1 && length==0);
  enqueue((const uint8_t *)"LA10B20E",8,&pc); hold_command=1; sockets[0][1]=0x40;
  uint32_t before=transfers;
  assert(W5500_UDP_Receive(buffer,64,&length,&peer)==0 && transfers-before==1);
  hold_command=0; sockets[0][1]=0;
  assert(W5500_UDP_Receive(buffer,64,&length,&peer)==1);

  /* A multi-motor-sized payload spans multiple bounded SPI bursts and ring wrap. */
  uint8_t large[W5500_UDP_MAX_PAYLOAD + 1U];
  for (unsigned i=0;i<sizeof(large);i++) large[i]=(uint8_t)i;
  set16(0x28,TEST_RING_SIZE-20); released_rx=TEST_RING_SIZE-20;
  enqueue(large,W5500_UDP_MAX_PAYLOAD,&pc);
  assert(W5500_UDP_Receive(buffer,sizeof(buffer),&length,&peer)==1);
  assert(length==W5500_UDP_MAX_PAYLOAD && !memcmp(buffer,large,length));
  enqueue(large,sizeof(large),&pc); enqueue((const uint8_t *)"LA10B20E",8,&pc);
  assert(W5500_UDP_Receive(buffer,sizeof(buffer),&length,&peer)==-1);
  assert(W5500_UDP_Receive(buffer,sizeof(buffer),&length,&peer)==1 && length==8);

  set16(0x24,TEST_RING_SIZE-20); released_tx=TEST_RING_SIZE-20;
  assert(W5500_UDP_Send(large,W5500_UDP_MAX_PAYLOAD,&pc,tick));
  assert(last_tx_length==W5500_UDP_MAX_PAYLOAD && !memcmp(last_tx,large,last_tx_length));
  W5500_UDP_Poll(++tick);
  assert(!W5500_UDP_Send(large,sizeof(large),&pc,tick));

  /* Send wraps TX memory and never waits for ARP/SENDOK. */
  boot_at(0);
  set16(0x24,65530); released_tx=65530; complete_send=0;
  assert(W5500_UDP_Send((const uint8_t *)"hello world",11,&pc,tick));
  assert(last_tx_length==11 && !memcmp(last_tx,"hello world",11) && get16(0x24)==5);
  assert(!memcmp(sockets[0]+12,pc.ip,4) && get16(16)==pc.port);
  assert(!W5500_UDP_Send(buffer,1,&pc,tick));
  sockets[0][2]=0x10; W5500_UDP_Poll(++tick);
  assert(w5500_diagnostics.tx_packet_count==1 && sockets[0][2]==0);
  assert(W5500_UDP_Send(buffer,1,&pc,tick)); tick+=500; W5500_UDP_Poll(tick);
  assert(!W5500_UDP_IsReady() && w5500_diagnostics.tx_timeout_count==1);
  /* An unanswered peer must not reset the PHY and disconnect the Ethernet cable. */
  assert(!reset_low && w5500_diagnostics.reset_count==1);
  finish_recovery();
  assert(w5500_diagnostics.reset_count==1 && w5500_diagnostics.socket_recovery_count==1);
  complete_send=1;
  assert(W5500_UDP_Send(buffer,1,&pc,tick)); W5500_UDP_Poll(++tick);
  assert(w5500_diagnostics.tx_packet_count==2);

  /* W5500's hardware ARP TIMEOUT also recovers only socket 0. */
  boot_at(0); complete_send=0;
  assert(W5500_UDP_Send(buffer,1,&pc,tick)); sockets[0][2]=0x08;
  W5500_UDP_Poll(++tick);
  assert(!W5500_UDP_IsReady() && !reset_low && w5500_diagnostics.reset_count==1);
  assert(w5500_diagnostics.last_error==W5500_ERROR_TX_TIMEOUT);
  finish_recovery(); assert(w5500_diagnostics.reset_count==1);

  /* Losing/replugging a cable must flush old packets without pulsing RST. */
  boot_at(0); enqueue((const uint8_t *)"old packet",10,&pc);
  common[0x2e]=0; tick+=20; W5500_UDP_Poll(tick);
  assert(!W5500_UDP_IsReady() && !reset_low && w5500_diagnostics.link_down_count==1);
  for (unsigned i=0;i<10000;i++) W5500_UDP_Poll(++tick);
  assert(!W5500_UDP_IsReady() && !reset_low && w5500_diagnostics.reset_count==1);
  assert(get16(0x26)==0);
  common[0x2e]=1; tick+=20; W5500_UDP_Poll(tick);
  assert(W5500_UDP_IsReady() && w5500_diagnostics.reset_count==1);

  /* A command that never clears cannot silently wedge both send and receive. */
  boot_at(0); sockets[0][1]=0x40; hold_command=1;
  W5500_UDP_Poll(++tick); tick+=20; W5500_UDP_Poll(tick);
  assert(!W5500_UDP_IsReady() && !reset_low);
  assert(w5500_diagnostics.last_error==W5500_ERROR_COMMAND_TIMEOUT);
  hold_command=0; sockets[0][1]=0; finish_recovery();
  assert(w5500_diagnostics.reset_count==1);

  /* Silent loss of the IP configuration is detected and repaired. */
  boot_at(0); common[15]=0; tick+=1000; W5500_UDP_Poll(tick);
  assert(!W5500_UDP_IsReady() && w5500_diagnostics.config_error_count==1);
  finish_recovery();
  assert(common[15]==192 && w5500_diagnostics.reset_count==1);

  /* A corrupted local UDP port is repaired even when Sn_SR still says UDP. */
  boot_at(0); sockets[0][4]=0; tick+=1000; W5500_UDP_Poll(tick);
  assert(!W5500_UDP_IsReady() && w5500_diagnostics.config_error_count==1);
  finish_recovery(); assert(get16(4)==MOTOR_NET_PORT && w5500_diagnostics.reset_count==1);

  /* A dropped startup write must be caught before the driver claims readiness. */
  boot_at(0); tick=0; W5500_UDP_Init(tick); drop_ip_write=1;
  tick=2; W5500_UDP_Poll(tick); tick=52; W5500_UDP_Poll(tick);
  assert(!W5500_UDP_IsReady() && w5500_diagnostics.config_error_count==1);
  uint32_t resets=w5500_diagnostics.reset_count;
  finish_recovery(); assert(w5500_diagnostics.reset_count==resets);

  /* A failed transfer latches the mock SPI bus until SPI1 itself is reset. */
  boot_at(0); spi_fail=1; W5500_UDP_Poll(++tick);
  assert(!W5500_UDP_IsReady() && !reset_low && spi_latched);
  assert(w5500_diagnostics.last_error==W5500_ERROR_SPI);
  assert(w5500_diagnostics.last_spi_error==0x20);
  finish_recovery();
  assert(spi_recoveries==1 && w5500_diagnostics.spi_recovery_count==1);
  assert(w5500_diagnostics.reset_count==1);

  /* Persistent bus faults escalate, but never create a fast PHY reset loop. */
  boot_at(UINT32_MAX-200); persistent_spi_fail=1;
  for (unsigned i=0;i<9000;i++) W5500_UDP_Poll(++tick);
  assert(!W5500_UDP_IsReady() && w5500_diagnostics.reset_count==2);
  persistent_spi_fail=0; finish_recovery();

  /* Batch processing consumes up to eight queued datagrams, preserving order. */
  boot_at(0); reset_application();
  for (unsigned i=0;i<MOTOR_NET_RX_PACKETS_PER_POLL+2;i++)
  {
    char text[24]; snprintf(text,sizeof(text),"LA%uB%uE",i,i);
    enqueue((const uint8_t *)text,(uint16_t)strlen(text),&pc);
  }
  Motorevo_ServiceNetwork(tick);
  assert(network_valid_command_count==MOTOR_NET_RX_PACKETS_PER_POLL);
  assert(motor_states[0].target_position_deg==MOTOR_NET_RX_PACKETS_PER_POLL-1);
  assert(get16(0x26)>0);
  Motorevo_ServiceNetwork(tick);
  assert(network_valid_command_count==MOTOR_NET_RX_PACKETS_PER_POLL+2 && get16(0x26)==0);

  /* Oversized datagrams count toward the batch bound and do not block valid ones. */
  boot_at(0); reset_application();
  enqueue(oversized,sizeof(oversized),&pc); enqueue((const uint8_t *)"LA10B20E",8,&pc);
  Motorevo_ServiceNetwork(tick);
  assert(network_valid_command_count==1 && motor_states[0].target_position_deg==10);
  assert(w5500_diagnostics.rx_dropped_count==1 && get16(0x26)==0);

  /* Exhausting the time budget yields to CAN even with more packets queued. */
  boot_at(0); reset_application();
  for (unsigned i=0;i<MOTOR_NET_RX_PACKETS_PER_POLL;i++)
    enqueue((const uint8_t *)"LA10B20E",8,&pc);
  spi_tick_every=8;
  Motorevo_ServiceNetwork(tick);
  assert(network_valid_command_count>0 && network_valid_command_count<MOTOR_NET_RX_PACKETS_PER_POLL);
  assert(get16(0x26)>0);
  spi_tick_every=0;
  Motorevo_ServiceNetwork(tick);
  assert(network_valid_command_count==MOTOR_NET_RX_PACKETS_PER_POLL && get16(0x26)==0);

  /* Feedback is scheduled at 5 ms, without sending on every main-loop poll. */
  boot_at(0); reset_application(); command("LA10B20E");
  feedback(0,-30,0); feedback(1,20,0);
  uint32_t first_report=tick;
  Motorevo_ServiceFeedbackNetwork(tick);
  W5500_UDP_Poll(++tick);
  tick=first_report+MOTOR_NET_FEEDBACK_PERIOD_MS-1;
  Motorevo_ServiceFeedbackNetwork(tick);
  assert(network_feedback_tx_count==1);
  tick=first_report+MOTOR_NET_FEEDBACK_PERIOD_MS;
  Motorevo_ServiceFeedbackNetwork(tick);
  assert(network_feedback_tx_count==2);

  boot_at(0); reset_application();
  motor_startup_complete=0; command("VA0.3B0.3E");
  assert(network_startup_drop_count==1 && !motor_states[0].velocity_mode && !network_peer_valid);
  motor_startup_complete=1; command("VA0.3B0.3E");
  assert(network_valid_command_count==1 && network_peer_valid);
  assert(fabsf(motor_states[0].velocity_command_rad_s-0.3f)<0.0001f);
  uint8_t frames[2][8];
  for (unsigned i=0;i<2;i++) Motorevo_RunMotorControl(&motor_states[i],tick,0.005f,frames[i]);
  assert(fabsf(native_velocity(frames[0])+0.9f)<0.005f);
  assert(fabsf(native_velocity(frames[1])-0.3f)<0.005f);
  /* Malformed packets cannot alter either motor, replace the peer or refresh the watchdog. */
  const char *bad[]={"VA0.1B0.1","LA10B20ELA0B0E","VAabcB0E","LA10BbadE",
                     "garbage","VA4B0E","LA300B0E","E","", "VA0.3B0.3Ebad"};
  uint32_t last_valid=network_last_command_tick;
  for (unsigned i=0;i<sizeof(bad)/sizeof(bad[0]);i++) command(bad[i]);
  assert(network_last_command_tick==last_valid && network_valid_command_count==1);
  assert(network_invalid_command_count==sizeof(bad)/sizeof(bad[0]));
  assert(fabsf(motor_states[0].velocity_command_rad_s-0.3f)<0.0001f);
  tick=last_valid+499; Motorevo_ServiceNetwork(tick); assert(motor_states[0].velocity_mode);
  float hold_position=motor_states[0].command_position_rad;
  tick=last_valid+500; Motorevo_ServiceNetwork(tick);
  assert(!motor_states[0].velocity_mode && !motor_states[1].velocity_mode);
  assert(motor_states[0].velocity_command_rad_s==0 && motor_states[0].target_position_rad==hold_position);
  assert(network_velocity_timeout_count==1);
  Motorevo_ServiceNetwork(++tick); assert(network_velocity_timeout_count==1);

  command("LA30B30E\r\n");
  for (unsigned step=0;step<220;step++)
  {
    tick+=5; Motorevo_ServiceNetwork(tick);
    for (unsigned i=0;i<2;i++) Motorevo_RunMotorControl(&motor_states[i],tick,0.005f,frames[i]);
  }
  assert(fabsf(native_position(frames[0])*MOTOR_RAD_TO_DEG+90)<0.03f);
  assert(fabsf(native_position(frames[1])*MOTOR_RAD_TO_DEG-30)<0.03f);
  /* Native feedback -> output shaft angles -> UDP reply to the command source port. */
  feedback(0,-90,-0.9f); feedback(1,30,0.3f);
  assert(fabsf(motor_states[0].feedback_position_rad*MOTOR_RAD_TO_DEG-30)<0.01f);
  assert(fabsf(motor_states[0].feedback_velocity_rad_s-0.3f)<0.005f);
  Motorevo_ServiceFeedbackNetwork(tick);
  assert(last_tx_length<sizeof(last_tx)); last_tx[last_tx_length]=0;
  assert(strstr((char *)last_tx,"M1=+30.") && strstr((char *)last_tx,"M2=+29."));
  assert(get16(16)==pc.port && network_feedback_tx_count==1);
  tick++; W5500_UDP_Poll(tick); tick+=100; Motorevo_ServiceFeedbackNetwork(tick);
  last_tx[last_tx_length]=0; assert(!strcmp((char *)last_tx,"M1=NA,M2=NA\r\n"));

  /* Both signed conversions remain within the output limits, including quantization. */
  for (unsigned index=0;index<2;index++)
    for (int angle=-10;angle<=55;angle++)
      for (int velocity=-1;velocity<=1;velocity++)
      {
        MotorState_t *m=&motor_states[index];
        Motorevo_PackMit(angle*MOTOR_DEG_TO_RAD,velocity*0.5f,30,2,0,m,frames[index]);
        float output=native_position(frames[index])/m->gear_ratio*m->direction*MOTOR_RAD_TO_DEG;
        assert(output>=0 && output<=45);
        assert(fabsf(native_velocity(frames[index])-velocity*0.5f*m->gear_ratio*m->direction)<0.005f);
      }
  command("LA60B60E"); assert(fabsf(motor_states[0].target_position_deg-45)<0.001f);
  command("LA-10B-10E"); assert(motor_states[0].target_position_deg==0);

  /* Link loss and SPI faults immediately stop velocity target integration. */
  command("VA0.3B0.3E"); common[0x2e]=0; tick+=20; Motorevo_ServiceNetwork(tick);
  assert(!W5500_UDP_IsReady() && !network_peer_valid && !motor_states[0].velocity_mode);
  boot_at(0); reset_application(); command("VA0.3B0.3E");
  enqueue((const uint8_t *)"LA45B45E",8,&pc);
  spi_fail=1; Motorevo_ServiceNetwork(++tick);
  assert(!selected && !W5500_UDP_IsReady() && !motor_states[0].velocity_mode);
  tick+=1000; W5500_UDP_Poll(tick); tick+=2; W5500_UDP_Poll(tick);
  tick+=50; W5500_UDP_Poll(tick); tick+=100; Motorevo_ServiceNetwork(tick);
  assert(W5500_UDP_IsReady() && !motor_states[0].velocity_mode && get16(0x26)==0);

  /* Millisecond counter rollover does not extend velocity control indefinitely. */
  boot_at(UINT32_MAX-300); reset_application(); command("VA0.3B0.3E");
  last_valid=network_last_command_tick;
  tick=last_valid+499; Motorevo_ServiceNetwork(tick); assert(motor_states[0].velocity_mode);
  tick=last_valid+500; Motorevo_ServiceNetwork(tick); assert(!motor_states[0].velocity_mode);

  /* Wrong/missing chip is retried with bounded calls instead of blocking CAN control. */
  hardware_version=0xff; tick=0; W5500_UDP_Init(tick);
  tick=2; W5500_UDP_Poll(tick); tick=52; W5500_UDP_Poll(tick);
  assert(!W5500_UDP_IsReady() && w5500_diagnostics.chip_version==0xff);

  /* Echo does not require motor startup and preserves text, CR/LF and binary NUL. */
  boot_at(0); reset_application(); UdpEcho_Init(); motor_startup_complete=0;
  const uint8_t echo_text[]="hello STM32\r\n";
  enqueue(echo_text,sizeof(echo_text)-1,&pc);
  UdpEcho_Service(++tick);
  assert(last_tx_length==sizeof(echo_text)-1 && !memcmp(last_tx,echo_text,last_tx_length));
  assert(get16(16)==pc.port && !memcmp(sockets[0]+12,pc.ip,4));
  const uint8_t binary[]={0x00,0xff,0x45,0x0a,0x0d,0x80,0x00};
  enqueue(binary,sizeof(binary),&pc); UdpEcho_Service(++tick);
  assert(last_tx_length==sizeof(binary) && !memcmp(last_tx,binary,sizeof(binary)));
  assert(network_valid_command_count==0 && !motor_states[0].velocity_mode);
  assert(udp_echo_diagnostics.received_count==2 && udp_echo_diagnostics.queued_count==2);

  /* A busy sender retains the second payload AND its endpoint without taking a third. */
  boot_at(0); UdpEcho_Init(); complete_send=0;
  const W5500_Endpoint_t pc2={{192,168,10,101},6002};
  enqueue(echo_text,sizeof(echo_text)-1,&pc); UdpEcho_Service(++tick);
  enqueue(binary,sizeof(binary),&pc2); UdpEcho_Service(++tick);
  enqueue((const uint8_t *)"third",5,&pc);
  uint16_t queued_rx=get16(0x26);
  UdpEcho_Service(++tick);
  assert(get16(0x26)==queued_rx && udp_echo_diagnostics.queued_count==1);
  sockets[0][2]=0x10; UdpEcho_Service(++tick);
  assert(last_tx_length==sizeof(binary) && !memcmp(last_tx,binary,sizeof(binary)));
  assert(get16(16)==pc2.port && !memcmp(sockets[0]+12,pc2.ip,4));
  assert(get16(0x26)==queued_rx);
  sockets[0][2]=0x10; UdpEcho_Service(++tick);
  assert(last_tx_length==5 && !memcmp(last_tx,"third",5) && get16(16)==pc.port);

  /* Oversize/empty datagrams are dropped whole; the next valid packet still echoes. */
  boot_at(0); UdpEcho_Init();
  enqueue(large,sizeof(large),&pc); UdpEcho_Service(++tick);
  enqueue(binary,0,&pc); UdpEcho_Service(++tick);
  enqueue(large,W5500_UDP_MAX_PAYLOAD,&pc); UdpEcho_Service(++tick);
  assert(last_tx_length==W5500_UDP_MAX_PAYLOAD && !memcmp(last_tx,large,last_tx_length));
  assert(udp_echo_diagnostics.dropped_count==2 && udp_echo_diagnostics.queued_count==1);

  /* Reconnection must not reply with a payload saved from the previous link. */
  boot_at(0); UdpEcho_Init(); complete_send=0;
  enqueue(echo_text,sizeof(echo_text)-1,&pc); UdpEcho_Service(++tick);
  enqueue(binary,sizeof(binary),&pc2); UdpEcho_Service(++tick);
  common[0x2e]=0; tick+=20; UdpEcho_Service(tick);
  assert(!W5500_UDP_IsReady() && udp_echo_diagnostics.dropped_count==1);
  common[0x2e]=1;
  for (unsigned i=0; i<350 && !W5500_UDP_IsReady(); i++) UdpEcho_Service(++tick);
  assert(W5500_UDP_IsReady() && udp_echo_diagnostics.queued_count==1);
  assert(w5500_diagnostics.reset_count==1);

  puts("PASS: W5500 SPI framing, UDP packet boundaries, buffer/pointer wrap, oversize discard,");
  puts("      bounded send/timeout, motor direction/ratios/limits, feedback routing, invalid packets,");
  puts("      startup rejection, velocity watchdog, link/SPI failure recovery and timer rollover.");
  puts("      512-byte payloads, 16 KiB rings, bounded RX batches and 5 ms feedback scheduling.");
  puts("      UDP echo byte identity, binary data, busy TX and source routing.");
  puts("      PHY-preserving link/ARP recovery, command watchdog, config readback, SPI recovery,");
  puts("      persistent-fault reset cooldown and recovery across timer rollover.");
  return 0;
}
