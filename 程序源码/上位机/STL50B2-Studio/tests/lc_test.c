#include <assert.h>
#include "../stm32/Hardware/LC.h"

static LCFrame frame(uint32_t seq,int speed,int turn) {
    LCFrame f={{'L','C',1,seq,seq>>8,seq>>16,seq>>24,speed,turn,0}};
    uint16_t c=LC_CRC(f.bytes);
    f.bytes[10]=c;
    f.bytes[11]=c>>8;
    return f;
}

int main(void) {
    LCParser parser={0};
    LCFrame f=frame(1,42,-30),out;
    LCTarget t={0};
    const uint8_t expected[12]={0x4c,0x43,3,1,0,0,0,0x2a,0xe2,0,3,0x41};
    assert(f.bytes[10]==0xa5 && f.bytes[11]==0xce);
    assert(!LC_Accept(&t,&f,5,5,1,1));
    LCFrame sync=frame(0xffffffffu,0,0);
    assert(LC_Accept(&t,&sync,7,7,1,1));
    assert(!LC_Feed(&parser,'L',&out));
    for(int k=0;k<6;k++) assert(!LC_Feed(&parser,f.bytes[k],&out));
    for(int k=0;k<12;k++) assert(LC_Feed(&parser,f.bytes[k],&out)==(k==11));
    assert(LC_Accept(&t,&out,8,8,1,1));
    assert(!memcmp(expected,out.bytes,12));
    const uint8_t sample[12]={0x4c,0x43,5,1,0,0,0,0x32,0xec,5,0xa0,0x58};
    LCFrame odom=LC_Odom(out,100,-.4f,2.5f);
    assert(!memcmp(odom.bytes,sample,12) && !LC_Valid(&odom));
    assert(!LC_Accept(&t,&f,9,9,1,1));
    assert(t.speed==42 && t.turn==-30);
    f=frame(2,101,0);
    assert(!LC_Valid(&f));
    f=frame(2,10,5);
    f.bytes[8]^=1;
    assert(!LC_Valid(&f));
    LC_Guard(&t,258,1,1);
    assert(!t.synced && !t.speed && !t.turn);
    sync=frame(3,0,0);
    assert(!LC_Accept(&t,&sync,400,320,1,1));
    assert(!LC_Accept(&t,&sync,400,400,0,1));
    assert(LC_Accept(&t,&sync,400,400,1,1));
    f=frame(4,10,5);
    assert(!LC_Accept(&t,&f,410,410,1,0));
    assert(!t.speed && !t.synced);
    return 0;
}
