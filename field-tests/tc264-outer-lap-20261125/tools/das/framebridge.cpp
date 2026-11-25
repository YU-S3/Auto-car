#include <cstdlib>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include "mcd_api.h"
static mcd_server_st* server; static mcd_core_st* cores[2]{};static uint32_t space=0;
static int ok(mcd_return_et r,mcd_core_st* c=nullptr){if(r){mcd_error_info_st e{};mcd_qry_error_info_f(c,&e);std::fprintf(stderr,"MCD %d %s\n",int(r),e.error_str);return 0;}return 1;}
#define API extern "C" __declspec(dllexport)
API int start(){
 const char* probe=std::getenv("WENJIE_DAP_ID");if(!probe || !*probe)return 0;
 mcd_api_version_st api={MCD_API_VER_MAJOR,MCD_API_VER_MINOR,MCD_API_VER_AUTHOR};mcd_impl_version_info_st imp{};
 if(!ok(mcd_initialize_f(&api,&imp)))return 0;
 uint32_t n=2;mcd_server_info_st v[2]{};
 if(!ok(mcd_qry_servers_f("localhost",1,0,&n,v))||n!=1||!strstr(v[0].acc_hw,probe))return 0;
 if(!ok(mcd_open_server_f("","",&server)))return 0;
 mcd_core_con_info_st s[2]{},d[2]{},c[3]{};n=2;
 if(!ok(mcd_qry_systems_f(0,&n,s))||n!=1)return 0;n=2;
 if(!ok(mcd_qry_devices_f(s,0,&n,d))||n!=1||!strstr(d[0].device,"TC26"))return 0;n=3;
 if(!ok(mcd_qry_cores_f(d,0,&n,c))||n!=2)return 0;
 for(unsigned i=0;i<2;i++)if(!ok(mcd_open_core_f(c+i,&cores[i])))return 0;
 mcd_memspace_st ms[32]{};n=32;if(!ok(mcd_qry_mem_spaces_f(cores[0],0,&n,ms)))return 0;
 for(uint32_t i=0;i<n;i++)std::printf("space %u %s\n",ms[i].mem_space_id,ms[i].mem_space_name);
 fflush(stdout);if(n>0)space=ms[0].mem_space_id;
 return 1;
}
API int corestate(int i){mcd_core_state_st s{};if(!cores[i]||!ok(mcd_qry_state_f(cores[i],&s),cores[i]))return -1;return s.state;}
API int stopcore(int i){return ok(mcd_stop_f(cores[i],0),cores[i]);}
API int runcore(int i){return ok(mcd_run_f(cores[i],0),cores[i]);}
API int transfer(uint32_t address,void* data,uint32_t length,int wr){
 mcd_tx_st t{};t.addr.mem_space_id=space;t.addr.address=address;t.access_type=wr?MCD_TX_AT_W:MCD_TX_AT_R;t.data=(uint8_t*)data;t.num_bytes=length;
 mcd_txlist_st list{&t,1,0};return ok(mcd_execute_txlist_f(cores[0],&list),cores[0])&&list.num_tx_ok==1&&t.num_bytes_ok==length;
}
API void finish(){for(int i=1;i>=0;i--)if(cores[i])mcd_close_core_f(cores[i]);if(server)mcd_close_server_f(server);mcd_exit_f();}

