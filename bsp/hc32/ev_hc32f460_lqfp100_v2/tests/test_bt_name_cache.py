"""Production AC63 name cache, tested with a simulated atomic syscfg backend."""
import argparse,os,re,shutil,subprocess,tempfile
from pathlib import Path
from test_ntn_control import function
BSP=Path(__file__).resolve().parents[1]
STUBS=r'''
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include "ntn_link.h"
#include "bt_name_policy.h"
typedef uint8_t u8;typedef uint16_t u16;typedef uint32_t u32;typedef int32_t s32;
#define VM_NTN_NAME_A 44
#define VM_NTN_NAME_B 45
#define NTN_NAME_RECORD_SIZE 42U
static u32 ntn_name_generation,ntn_name_revision;
static u8 ntn_name_slot=VM_NTN_NAME_B;
static char ntn_cached_name[32],local_name[32];
static unsigned char storage[2][NTN_NAME_RECORD_SIZE];
static int writes,fail_write,corrupt_read,connected,ble_connected,hci,ble_adv_refreshes;
static char ble_adv_name[32];
static u8 ae10_buf[4]={0x5a,0xa5,0xc3,0x7e};
static u8 last_wire_kind,last_wire_payload[64],ntn_name_error;
static u16 last_wire_id,last_wire_len;
static int wire_sends;
typedef int OS_MUTEX;
static int os_mutex_pend(OS_MUTEX *m,int t){(void)m;(void)t;return 0;}
static int os_mutex_post(OS_MUTEX *m){(void)m;return 0;}
static void stub_on_rx(unsigned char kind,unsigned short id,const unsigned char *p,unsigned short n) {
 wire_sends++;last_wire_kind=kind;last_wire_id=id;last_wire_len=n;memcpy(last_wire_payload,p,n);
}
struct stub_uart { void (*write)(const u8 *,u32); };
static void stub_uart_write(const u8 *buf,u32 len) {
 static ntnl_decoder dec;
 memset(&dec,0,sizeof(dec));
 ntnl_feed(&dec,buf,len,stub_on_rx);
}
static struct stub_uart s_uart={stub_uart_write},*ntn_uart=&s_uart;
static OS_MUTEX ntn_link_tx_lock;
static void transport_uart_rx_to_spp(u8 *d,u16 n){(void)d;(void)n;}
static void ble_trans_get_ae10_token(u8 out[4]) {
 if (ble_connected) memcpy(out,ae10_buf,4);
 else memset(out,0,4);
}
static int syscfg_read(int id,void *out,unsigned len) {
 assert(len==NTN_NAME_RECORD_SIZE);memcpy(out,storage[id-44],len);
 if(corrupt_read)((u8 *)out)[20]^=1;
 return len;
}
static int syscfg_write(int id,const void *in,unsigned len) {
 if(fail_write)return -1;writes++;memcpy(storage[id-44],in,len);return len;
}
static const u8 *bt_get_mac_addr(void) {static u8 mac[]={0xc0,0xd7,0xfd,0x72,0xd9,0x98};return mac;}
static void bt_set_local_name(char *name,u8 n) {assert(n<=31);memcpy(local_name,name,n);local_name[n]=0;}
static const char *bt_get_local_name(void) {return local_name;}
static int transport_spp_is_connected(void) {return connected;}
static int ble_trans_is_connected(void) {return ble_connected;}
static void ble_trans_refresh_adv_name(const char *name) {ble_adv_refreshes++;strcpy(ble_adv_name,name);}
static void lmp_hci_write_local_name(const char *name) {hci++;assert(!strcmp(local_name,name));}
'''
CASES=r'''
int main(void) {
 int count;u8 old_slot;
 ntn_name_revision=0;ntn_name_boot();assert(!strcmp(local_name,"NTN-Terminal-98D972FDD7C0"));
 assert(writes==0);puts("PASS missing/corrupt cache boots unique MAC name without writes");
 assert(ntn_name_save("Cache_A")==0);old_slot=ntn_name_slot;assert(writes==1);
 assert(ntn_name_save("Cache_A")==0&&writes==1);puts("PASS same-name retries do not rewrite VM");
 connected=1;ntn_name_apply_idle();assert(!strcmp(local_name,"NTN-Terminal-98D972FDD7C0")&&hci==0&&ble_adv_refreshes==0);
 connected=0;ble_connected=1;ntn_name_apply_idle();assert(!strcmp(local_name,"NTN-Terminal-98D972FDD7C0")&&hci==0&&ble_adv_refreshes==0);
 ble_connected=0;ntn_name_apply_idle();assert(!strcmp(local_name,"Cache_A")&&!strcmp(ble_adv_name,"Cache_A")&&hci==1&&ble_adv_refreshes==1);
 puts("PASS SPP/BLE connected rename preserves response channel; idle applies RAM, HCI and BLE adv");
 assert(ntn_name_save("Cache_B")==0&&ntn_name_slot!=old_slot);
 ntn_cached_name[0]=local_name[0]=0;ntn_name_generation=0;ntn_name_boot();assert(!strcmp(local_name,"Cache_B"));
 puts("PASS reboot chooses newest valid persistent slot");
 storage[ntn_name_slot-44][15]^=1;ntn_name_boot();assert(!strcmp(local_name,"Cache_A"));
 puts("PASS torn newest slot falls back to previous valid name");
 fail_write=1;count=writes;assert(ntn_name_save("Unwritten")<0&&writes==count&&!strcmp(ntn_cached_name,"Cache_A"));fail_write=0;
 puts("PASS VM write failure retains previous applied/desired cache");
 corrupt_read=1;assert(ntn_name_save("VerifyFailure")<0&&!strcmp(ntn_cached_name,"Cache_A"));corrupt_read=0;
 puts("PASS VM readback failure is not acknowledged as saved");
 assert(ntn_name_save("Final_Name")==0);ntn_name_boot();assert(!strcmp(local_name,"Final_Name"));
 puts("PASS subsequent successful transaction recovers");

 /* Verify 4-way protocol framing, 31B max name + 4B token = 48B, wrong length/id, and disconnect clear */
 assert(ntn_name_save("NTN-Terminal-123456789012345678")==0);
 ntn_name_apply_idle();assert(strlen(local_name)==31);
 ble_connected=1;wire_sends=0;
 ntn_link_receive(NTNL_INFO,0x1234,NULL,0);
 assert(wire_sends==1 && last_wire_kind==NTNL_REPLY && last_wire_id==0x1234 && last_wire_len==13+31);
 puts("PASS legacy NTNL_INFO returns 13+n (44B for 31B name) for old-MCU compatibility");
 ntn_link_receive(NTNL_INFO_EXT,0x1235,NULL,0);
 assert(wire_sends==2 && last_wire_id==0x1235 && last_wire_len==13+31+4);
 assert(!memcmp(last_wire_payload+44,ae10_buf,4));
 ble_connected=0;
 ntn_link_receive(NTNL_INFO_EXT,0x1236,NULL,0);
 assert(wire_sends==3 && last_wire_len==48 && !memcmp(last_wire_payload+44,"\0\0\0\0",4));
 ntn_link_receive(NTNL_INFO_EXT,0,NULL,0);
 ntn_link_receive(NTNL_INFO_EXT,0x1237,ae10_buf,1);
 assert(wire_sends==3);
 puts("PASS NTNL_INFO_EXT 48B 31B+token reply, disconnect token zeroing, and invalid frame rejection");
 puts("All 10 production VM cache & protocol groups passed");return 0;
}
'''
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--sdk',required=True,type=Path);args=parser.parse_args()
 source=(args.sdk/'apps/spp_and_le/modules/bt/bt_name_link_impl.h').read_text(encoding='utf-8')
 funcs=['ntn_name_get32','ntn_name_put32','ntn_name_record_ok','ntn_name_boot','ntn_name_save','ntn_name_apply_idle','ntn_link_write','ntn_name_reply_ex','ntn_name_reply','ntn_link_receive']
 code=STUBS+'\n'.join(function(source,n) for n in funcs)+CASES
 with tempfile.TemporaryDirectory(prefix='bt_cache_') as tmp:
  p=Path(tmp)/'test.c';exe=Path(tmp)/('test.exe' if os.name=='nt' else 'test');p.write_text(code,encoding='utf-8')
  subprocess.run([os.environ.get('HOST_CC') or shutil.which('gcc'),'-std=c99','-Wall','-Wextra','-Werror','-I',str(BSP/'applications'),str(p),'-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
if __name__=='__main__':main()
