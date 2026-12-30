#include "Board/Mc02CanProtocol.h"
#include <stdio.h>
static int fails=0;
#define CHECK(c) do{if(!(c)){printf("FAIL %d %s\n",__LINE__,#c);fails++;}}while(0)
int main(void){uint8_t fb[8]={0},d[8]={3,0,0x33,8,0,0,0,0};
CHECK(Mc02Can_CheckRx(1,0x201,8,fb,true)==MC02_CAN_OK);
CHECK(Mc02Can_CheckTx(1,0x200,8,fb)==MC02_CAN_OK);
CHECK(Mc02Can_CheckTx(2,0x7FF,4,d)==MC02_CAN_OK);
CHECK(Mc02Can_CheckTx(2,3,8,d)==MC02_CAN_OK);
CHECK(Mc02Can_CheckTx(2,4,8,d)==MC02_CAN_OK);
#if defined(MC02_BOARD1_LEGS_ONLY)
CHECK(Mc02Can_CheckRx(2,0,8,(const uint8_t[8]){3,0,0,0,0,0,0,0},true)==MC02_CAN_OK);
CHECK(Mc02Can_CheckRx(2,0,8,(const uint8_t[8]){1,0,0,0,0,0,0,0},true)==MC02_CAN_REJECT_PAYLOAD);
CHECK(Mc02Can_CheckTx(2,0x7FF,4,(const uint8_t[4]){1,0,0x33,8})==MC02_CAN_REJECT_PAYLOAD);
CHECK(Mc02Can_CheckTx(2,1,8,d)==MC02_CAN_REJECT_ID);
CHECK(Mc02Can_CheckTx(2,2,8,d)==MC02_CAN_REJECT_ID);
CHECK(Mc02Can_CheckTx(2,5,8,d)==MC02_CAN_REJECT_ID);
#else
CHECK(Mc02Can_CheckTx(2,1,8,d)==MC02_CAN_OK);
CHECK(Mc02Can_CheckTx(2,5,8,d)==MC02_CAN_REJECT_ID);
#endif
CHECK(Mc02Can_CheckTx(2,3,8,NULL)==MC02_CAN_REJECT_PAYLOAD);
CHECK(Mc02Can_CheckTx(3,3,8,d)==MC02_CAN_REJECT_ID);
CHECK(Mc02Can_CheckTx(3,0x310,8,d)==MC02_CAN_REJECT_ID); /* 板1单板模式CAN3整路静默 */
CHECK(Mc02Can_CheckRx(3,0x311,8,fb,true)==MC02_CAN_REJECT_ID);
CHECK(Mc02Can_CheckRx(3,0x201,8,fb,true)==MC02_CAN_REJECT_ID);
CHECK(Mc02Can_CheckTx(1,0x1FF,8,fb)==MC02_CAN_REJECT_ID);
if(fails){printf("FAILED %d\n",fails);return 1;} printf("ok board1 single route\n");return 0;}
