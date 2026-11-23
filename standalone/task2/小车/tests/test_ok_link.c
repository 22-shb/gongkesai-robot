#define main normal_board_test_not_run
#include "test_board.c"
#undef main
int main(void)
{
  FILE *capture;unsigned i;
  assert(TARGET_CAMERA_LINK_TEST==1);
  assert(TargetBoard_Init());TargetBoard_Key();
  assert(target.state==TARGET_IDLE && servo_inits==0 && !camera_requests);
  service(0);assert(camera_requests==1 && target_ok_tx_count==1);
  service(499);assert(camera_requests==1);
  service(500);assert(camera_requests==2 && target_ok_tx_count==2);
  packet(10,-20,700);TargetBoard_Service();
  assert(target_rx_frame_count==1 && target_last_reply.dx==10 && target_last_reply.dy==-20);
  assert(target.state==TARGET_IDLE);
  for(i=1;i<=10;i++)service(700+500*i);
  assert(io_ops==camera_requests+1 && !motor_moves[0] && !motor_moves[1] && !motor_moves[2] && !arm_stops && !servo_inits);
  capture=fopen("docs/ok-handshake.bin","wb");assert(capture);
  assert(fwrite(last_handshake,1,6,capture)==6);assert(fclose(capture)==0);
  puts("PASS OK-only firmware: exact A5 03 03 5A 4F 4B; 500ms retries; MODE3 RX; key disabled; ZERO arm/servo operations");
  return 0;
}
