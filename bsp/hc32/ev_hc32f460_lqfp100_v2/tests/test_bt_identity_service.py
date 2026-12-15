"""Exercise production service state transitions with mocked OS/flash/UART ports."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
BSP=Path(__file__).resolve().parents[1]
STUBS=r'''
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <assert.h>
typedef unsigned char rt_uint8_t;
typedef unsigned short rt_uint16_t;
typedef unsigned rt_uint32_t,rt_tick_t;
typedef int rt_int32_t,rt_bool_t,rt_err_t;
typedef size_t rt_size_t;
struct rt_mutex {int locked;};
#define RT_TRUE 1
#define RT_FALSE 0
#define RT_NULL NULL
#define RT_EOK 0
#define RT_ERROR 1
#define RT_EINVAL 10
#define RT_ENOMEM 5
#define RT_WAITING_FOREVER -1
#define INIT_APP_EXPORT(x)
#define RT_UNUSED(x) (void)(x)
#define rt_snprintf snprintf
typedef struct {char ble_name[32],dev_sn[33];rt_uint8_t mode;} param_bt_config_t;
static param_bt_config_t config={"NTN-Terminal","",1};
static unsigned now=6000,writes,queries,revision_on_wire;static int fail_save,quiet=1,debug_lock,race,suppress_imei;
static int sim_ac63_mode; /* 0=manual reply, 1=new AC63 auto-reply, 2=old AC63 (ignores NTNL_INFO_EXT), 3=invalid MAC reply, 4=stale reply then real reply */
static int sim_bt_power = 1;
static int sim_tx_fail = 0;
static int sim_preempt_poll = 0;
static unsigned short sim_stale_id = 0;
static unsigned char sim_conn_flags=2,sim_ae10[4]={0x5a,0xa5,0xc3,0x7e};
static unsigned short wire_id;static unsigned char wire_kind;static char wire_name[32];
static unsigned rt_tick_get(void) {return now;}
static unsigned rt_tick_from_millisecond(unsigned v) {return v;}
static void rt_thread_mdelay(unsigned ms) {now+=ms;}
void bt_identity_link_reply(rt_uint16_t id,const rt_uint8_t *p,rt_uint16_t len);
void bt_identity_poll(char *response,rt_size_t response_size);
static void put32(rt_uint8_t *p,rt_uint32_t v);
static int rt_mutex_init(struct rt_mutex *m,const char *n,int flags) {(void)n;(void)flags;m->locked=0;return 0;}
#define RT_IPC_FLAG_PRIO 0
static int rt_mutex_take(struct rt_mutex *m,int timeout) {(void)timeout;assert(!m->locked);m->locked=1;return 0;}
static void rt_mutex_release(struct rt_mutex *m) {assert(m->locked);m->locked=0;}
static void param_get_bt_snapshot(param_bt_config_t *c) {*c=config;}
static int param_set_bt_name(const char *name,unsigned char mode,int save) {
 (void)save;if(fail_save)return -1;
 if(config.mode!=mode || strcmp(config.ble_name,name)){writes++;strcpy(config.ble_name,name);config.mode=mode;}
 return 0;
}
static int hw_power_bt_get(void) {return sim_bt_power;}
static int pc_rs232_is_idle(unsigned t) {(void)t;return quiet;}
static int ntn_debug_lock_is_held(void) {return debug_lock;}
static size_t ble_management_send(unsigned char kind,unsigned short id,const void *payload,unsigned short len) {
 const unsigned char *p=payload;wire_kind=kind;wire_id=id;
 if(sim_tx_fail) return 0;
 if(len) {revision_on_wire=((unsigned)p[0]<<24)|((unsigned)p[1]<<16)|((unsigned)p[2]<<8)|p[3];
 memcpy(wire_name,p+4,len-4);wire_name[len-4]=0;}
 if(sim_preempt_poll) {
  char tmp[64];
  sim_preempt_poll=0;
  bt_identity_poll(tmp,sizeof(tmp));
 }
 if(sim_ac63_mode==3 && kind==18U) {
  unsigned char bad[14]={0};bad[12]=1;bad[13]='X';
  bt_identity_link_reply(id,bad,sizeof(bad));
 } else if(sim_ac63_mode==4 && kind==18U) {
  unsigned char rp[48];const char *nm=config.ble_name;unsigned n=(unsigned)strlen(nm);
  rp[0]=0;rp[1]=sim_conn_flags;
  rp[2]=0xc0;rp[3]=0xd7;rp[4]=0xfd;rp[5]=0x72;rp[6]=0xd9;rp[7]=0x98;
  put32(rp+8,1U);rp[12]=(unsigned char)n;memcpy(rp+13,nm,n);
  memcpy(rp+13+n,sim_ae10,4);
  bt_identity_link_reply(sim_stale_id,rp,(rt_uint16_t)(17+n)); /* stale prior background id must be ignored */
  bt_identity_link_reply(id,rp,(rt_uint16_t)(17+n));
 } else if(sim_ac63_mode==5 && kind==18U) {
  unsigned char rp[48];const char *nm=config.ble_name;unsigned n=(unsigned)strlen(nm);
  rp[0]=0;rp[1]=sim_conn_flags;
  rp[2]=0xc0;rp[3]=0xd7;rp[4]=0xfd;rp[5]=0x72;rp[6]=0xd9;rp[7]=0x98;
  put32(rp+8,1U);rp[12]=(unsigned char)n;memcpy(rp+13,nm,n);
  memcpy(rp+13+n,sim_ae10,4);
  bt_identity_link_reply(sim_stale_id,rp,(rt_uint16_t)(17+n)); /* ONLY stale id arrives -> EXT must still time out */
 } else if((sim_ac63_mode==1 || sim_ac63_mode==2) && (kind==16U || (kind==18U && sim_ac63_mode==1))) {
  unsigned char rp[48];const char *nm=config.ble_name;unsigned n=(unsigned)strlen(nm);
  rp[0]=0;rp[1]=sim_conn_flags;
  rp[2]=0xc0;rp[3]=0xd7;rp[4]=0xfd;rp[5]=0x72;rp[6]=0xd9;rp[7]=0x98;
  put32(rp+8,1U);rp[12]=(unsigned char)n;memcpy(rp+13,nm,n);
  if(kind==18U){memcpy(rp+13+n,sim_ae10,4);bt_identity_link_reply(id,rp,(rt_uint16_t)(17+n));}
  else bt_identity_link_reply(id,rp,(rt_uint16_t)(13+n));
 }
 return len+1;
}
static int ntn_identity_query(const char *,char *,size_t);
'''
CASES=r'''
static int ntn_identity_query(const char *cmd,char *out,size_t capacity) {
 queries++;
 if(race){char result[640];race=0;bt_identity_command("AT+MCUBTNAME=RaceManual",result,sizeof(result));}
 if(!strcmp(cmd,"AT+CGSN=1") && suppress_imei){snprintf(out,capacity,"ERROR\r\n");return -1;}
 snprintf(out,capacity,!strcmp(cmd,"AT+CGSN=0")?"+CGSN:yixing_249_005\r\nOK\r\n":"+CGSN:862130042600001\r\nOK\r\n");
 return 0;
}
static void reply(unsigned char status,unsigned revision,const char *name,unsigned short id) {
 unsigned char p[44];unsigned n=strlen(name);p[0]=status;p[1]=status==1;
 p[2]=0xc0;p[3]=0xd7;p[4]=0xfd;p[5]=0x72;p[6]=0xd9;p[7]=0x98;
 put32(p+8,revision);p[12]=n;memcpy(p+13,name,n);bt_identity_link_reply(id,p,n+13);
}
int main(void) {
 char scratch[2049],out[640];unsigned count,rev;unsigned short old_id;
 assert(bt_identity_init()==0);bt_identity_poll(scratch,sizeof(scratch));assert(wire_kind==NTNL_INFO);
 reply(0,0,"NTN-Terminal-98D972FDD7C0",wire_id);
 now+=2000;bt_identity_poll(scratch,sizeof(scratch));
 assert(!strcmp(config.ble_name,"NTN-Terminal-862130042600001") && strlen(config.ble_name)==28 && wire_kind==NTNL_SET_NAME);
 reply(0,s_revision,wire_name,wire_id);assert(!strcmp(s_state,"APPLIED") && !strcmp(s_source,"IMEI"));
 count=writes;assert(bt_identity_command("AT+MCUBTIDENT?",out,sizeof(out)) && writes==count);
 assert(strstr(out,"\"applied\":\"NTN-Terminal-862130042600001\"") && strstr(out,"\"link_version\":1") && strstr(out,"\"connected\":false"));
 puts("PASS AUTO default NTN IMEI (28B), paired UART readback and read-only MCUBTIDENT");
 assert(bt_identity_command("AT+MCUBTNAME=Manual_A",out,sizeof(out)));
 assert(config.mode==2 && !strcmp(s_source,"MANUAL") && !strcmp(s_state,"PENDING"));
 count=writes;rev=s_revision;bt_identity_command("AT+MCUBTNAME=Manual_A",out,sizeof(out));
 assert(writes==count && rev==s_revision);puts("PASS repeated setting is idempotent");
 now+=2000;bt_identity_poll(scratch,sizeof(scratch));old_id=wire_id;
 reply(0,rev-1,"Manual_A",wire_id);assert(strcmp(s_state,"APPLIED"));
 now+=2000;bt_identity_poll(scratch,sizeof(scratch));reply(0,rev,"Manual_A",old_id);
 assert(s_waiting==wire_id);reply(1,rev,"NTN-Terminal-yixing_249_005",wire_id);
 assert(!strcmp(s_state,"DEFERRED") && s_error==0);puts("PASS stale revision/id ignored and connected rename deferred");
 now+=2000;bt_identity_poll(scratch,sizeof(scratch));reply(0,rev,"Manual_A",wire_id);
 assert(!strcmp(s_state,"APPLIED"));puts("PASS deferred apply reconciles on next real readback");
 fail_save=1;bt_identity_command("AT+MCUBTNAME=Unwritten",out,sizeof(out));
 assert(strstr(out,"ERROR")&&!strcmp(config.ble_name,"Manual_A"));fail_save=0;
 puts("PASS flash-save failure never changes accepted policy");
 bt_identity_command("AT+MCUBTNAME=",out,sizeof(out));assert(strstr(out,"ERROR"));
 bt_identity_command("AT+MCUBTNAME=bad,name",out,sizeof(out));assert(strstr(out,"ERROR"));
 bt_identity_command("AT+MCUBTNAME=12345678901234567890123456789012",out,sizeof(out));assert(strstr(out,"ERROR"));
 bt_identity_command("AT+MCUBTNAME=AUTO",out,sizeof(out));assert(config.mode==2&&!strcmp(config.ble_name,"AUTO"));
 puts("PASS invalid names rejected; literal AUTO remains manual");
 bt_identity_command("AT+MCUBTNAMEAUTO",out,sizeof(out));assert(config.mode==1);
 assert(!strcmp(config.ble_name,"NTN-Terminal-862130042600001"));
 race=1;bt_identity_sn_changed();now+=2000;bt_identity_poll(scratch,sizeof(scratch));
 assert(config.mode==2&&!strcmp(config.ble_name,"RaceManual"));
 puts("PASS old background identity result cannot override a manual request");
 strcpy(config.dev_sn,"TERM0001");bt_identity_command("AT+MCUBTNAMEAUTO",out,sizeof(out));
 assert(!strcmp(config.ble_name,"NTN-Terminal-862130042600001") && !strcmp(s_source,"IMEI"));
 /* Simulate boot before MS150 IMEI query completes: persisted IMEI name must not flap to dev_sn. */
 s_imei[0]=0;suppress_imei=1;quiet=0;count=writes;
 now+=2000;bt_identity_poll(scratch,sizeof(scratch));
 assert(!strcmp(config.ble_name,"NTN-Terminal-862130042600001") && writes==count);
 /* When no persisted IMEI name exists and IMEI is unavailable, fall back to terminal SN / long-SN MAC. */
 strcpy(config.ble_name,"NTN-Terminal");bt_identity_command("AT+MCUBTNAMEAUTO",out,sizeof(out));
 assert(!strcmp(config.ble_name,"NTN-Terminal-TERM0001"));
 strcpy(config.dev_sn,"12345678901234567890123456789012");bt_identity_sn_changed();
 now+=2000;bt_identity_poll(scratch,sizeof(scratch));assert(strlen(config.ble_name)==31);
 assert(!strcmp(config.ble_name+19,"98D972FDD7C0"));
 suppress_imei=0;quiet=1;puts("PASS NTN IMEI priority, zero-write boot preservation, and terminal SN fallback");
 config.dev_sn[0]=0;quiet=0;count=queries;bt_identity_sn_changed();now+=2000;
 bt_identity_poll(scratch,sizeof(scratch));assert(queries==count);quiet=1;
 debug_lock=1;bt_identity_sn_changed();now+=2000;bt_identity_poll(scratch,sizeof(scratch));assert(queries==count);debug_lock=0;
 puts("PASS PC traffic and debug lease defer identity reads");
 now+=9000;bt_identity_poll(scratch,sizeof(scratch));assert(!s_online&&!s_actual[0]&&!strcmp(s_state,"LINK_TIMEOUT"));
 puts("PASS link loss clears actual name and does not claim applied");
 {
 unsigned char bad[14]={0};bad[12]=1;bad[13]='X';
 bt_identity_link_reply(wire_id,bad,sizeof(bad));
 assert(!s_online && !s_actual[0] && !strcmp(s_state,"INVALID_MAC"));
 }
 puts("PASS invalid MAC never claims unique/applied identity");
 {
  /* New MCU + New AC63 (31B max name + 4B token), New MCU + Old AC63 fallback, wrong len/id, SPP token & disconnect zeroing */
  strcpy(config.ble_name,"NTN-Terminal-123456789012345678");
  sim_ac63_mode=1;sim_conn_flags=2;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nOK\r\n") && strstr(out,"\"poll_ok\":true") && strstr(out,"\"poll_fallback\":false") && strstr(out,"\"poll_result\":\"OK\""));
  assert(strstr(out,"\"ae10_supported\":true") && strstr(out,"\"ae10\":\"5AA5C37E\"") && strstr(out,"\"conn_flags\":2"));
  /*BLE rejects POLL; RS232 rejects MCUBTTOKEN; BLE accepts MCUBTTOKEN */
  assert(bt_identity_command_ch("AT+MCUBTIDENT=POLL",out,sizeof(out),1) && strstr(out,"+MCUERROR:5"));
  assert(bt_identity_command_ch("AT+MCUBTTOKEN=a1b2c3d4",out,sizeof(out),0) && strstr(out,"+MCUERROR:5"));
  assert(bt_identity_command_ch("AT+MCUBTTOKEN=a1b2c3d4",out,sizeof(out),1) && strstr(out,"\"token\":\"A1B2C3D4\""));
  assert(bt_identity_command("AT+MCUBTIDENT?",out,sizeof(out)) && strstr(out,"\"ctrl_token\":\"A1B2C3D4\""));
  /* Unrequested 4B extension on legacy NTNL_INFO or wrong ID must be ignored */
  sim_ac63_mode=0;bt_identity_poll(scratch,sizeof(scratch));
  {
   unsigned char ext_unreq[32]={0};ext_unreq[1]=2;ext_unreq[2]=1;ext_unreq[12]=4;memcpy(ext_unreq+13,"TEST\x11\x22\x33\x44",8);
   bt_identity_link_reply(wire_id,ext_unreq,21);
   assert(s_waiting==wire_id); /* Ignored because s_waiting_ext was false */
   bt_identity_link_reply((rt_uint16_t)(wire_id+1),ext_unreq,17);
   assert(s_waiting==wire_id); /* Ignored wrong ID */
  }
  /* Disconnect clears ae10 and ctrl_token */
  sim_ac63_mode=1;sim_conn_flags=0;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\"ae10\":\"00000000\"") && strstr(out,"\"ctrl_token\":\"\""));
  /* New MCU + Old AC63: ignores NTNL_INFO_EXT, falls back to NTNL_INFO so link stays online & reports ae10_supported:false */
  sim_ac63_mode=2;sim_conn_flags=2;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nOK\r\n") && strstr(out,"\"poll_ok\":true") && strstr(out,"\"poll_fallback\":true") && strstr(out,"\"poll_result\":\"OK\""));
  assert(strstr(out,"\"link_version\":1") && strstr(out,"\"ae10_supported\":false") && strstr(out,"\"ae10\":\"\""));
  /* Active POLL must NEVER reuse cached snapshot on POWER_OFF, TX_FAIL, TIMEOUT, INVALID_MAC, and must ignore background poll preemption */
  assert(s_online);
  sim_bt_power=0;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nERROR\r\n") && strstr(out,"\"poll_ok\":false") && strstr(out,"\"poll_result\":\"POWER_OFF\""));
  assert(bt_identity_command("AT+MCUBTIDENT?",out,sizeof(out)) && strstr(out,"\r\nOK\r\n") && strstr(out,"\"poll_result\":\"SNAPSHOT\""));
  sim_bt_power=1;
  sim_tx_fail=1;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nERROR\r\n") && strstr(out,"\"poll_ok\":false") && strstr(out,"\"poll_result\":\"TX_FAIL\""));
  sim_tx_fail=0;
  sim_ac63_mode=0; /* Silent AC63 -> EXT + fallback both time out even while s_online==1 */
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nERROR\r\n") && strstr(out,"\"poll_ok\":false") && strstr(out,"\"poll_fallback\":true") && strstr(out,"\"poll_result\":\"TIMEOUT\""));
  /* Foreground POLL with background poll attempt concurrently during send must succeed on matched reply_id */
  sim_ac63_mode=1;sim_preempt_poll=1;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nOK\r\n") && strstr(out,"\"poll_ok\":true") && strstr(out,"\"poll_result\":\"OK\""));
  sim_preempt_poll=0;
  /* Stale prior background reply arriving while waiting for POLL must be rejected */
  sim_ac63_mode=0;bt_identity_poll(scratch,sizeof(scratch));sim_stale_id=wire_id;
  sim_ac63_mode=5;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nERROR\r\n") && strstr(out,"\"poll_ok\":false") && strstr(out,"\"poll_result\":\"TIMEOUT\""));
  sim_ac63_mode=4;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nOK\r\n") && strstr(out,"\"poll_ok\":true") && strstr(out,"\"poll_result\":\"OK\"") && s_last_reply_id!=sim_stale_id);
  /* INVALID_MAC returning for active req_id must abort POLL immediately with ERROR & INVALID_MAC */
  sim_ac63_mode=3;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nERROR\r\n") && strstr(out,"\"poll_ok\":false") && strstr(out,"\"poll_result\":\"INVALID_MAC\""));
  /* Second concurrent/back-to-back POLL overwrites s_poll_snap after release; snapshot captured under lock must remain self-consistent */
  sim_ac63_mode=1;sim_conn_flags=2;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nOK\r\n") && strstr(out,"\"poll_ok\":true"));
  sim_conn_flags=0;
  assert(bt_identity_command("AT+MCUBTIDENT=POLL",out,sizeof(out)));
  assert(strstr(out,"\r\nOK\r\n") && strstr(out,"\"connected\":false"));
  sim_ac63_mode=0;
 }
 puts("PASS 4-way MCU/AC63 token protocol, 31B+4B bounds, SPP token channel guard, Old-AC63 fallback, and strict active POLL proof");
 puts("All 13 production service groups passed");return 0;
}
'''
def main():
 source=(BSP/'applications/bt_identity.c').read_text(encoding='utf-8')
 source=re.sub(r'^#include .*$', '', source,flags=re.M)
 source=source.split('#ifdef RT_USING_FINSH')[0]
 code=STUBS+'\n#include "ntn_link.h"\n#include "bt_name_policy.h"\n'+source+CASES
 with tempfile.TemporaryDirectory(prefix='bt_service_') as tmp:
  p=Path(tmp)/'test.c';exe=Path(tmp)/('test.exe' if os.name=='nt' else 'test');p.write_text(code,encoding='utf-8')
  subprocess.run([os.environ.get('HOST_CC') or shutil.which('gcc'),'-std=c99','-Wall','-Wextra','-Werror','-I',str(BSP/'applications'),str(p),'-o',str(exe)],check=True)
  subprocess.run([str(exe)],check=True)
if __name__=='__main__':main()
