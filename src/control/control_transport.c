#include "control_internal.h"
#include "core_time.h"
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/stat.h>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static bool private_directory(const char *path) {
    if(mkdir(path,0700)!=0 && errno!=EEXIST)return false;
    struct stat s;return lstat(path,&s)==0 && S_ISDIR(s.st_mode) && s.st_uid==getuid() && !(s.st_mode&0077);
}
static void client_close(CmsClient *c){if(c->fd>=0)close(c->fd);c->fd=-1;c->received=c->expected=c->written=c->sent=0;}
static bool nonblock(int fd){int flags=fcntl(fd,F_GETFL,0);return flags>=0 && fcntl(fd,F_SETFL,flags|O_NONBLOCK)==0;}
static bool descriptor_write(ConnectedMechanicsAppContext *c) {
    CmsControlHost *h=c->control_host;char data[4096];CmsOutput o={data,0,sizeof(data),true};
    cms_out(&o,"{\"schema\":\"cms-local-control-endpoint/v1\",\"transport\":\"unix\",\"uid\":%lu,\"pid\":%ld,\"instance_id\":",(unsigned long)getuid(),(long)getpid());cms_string(&o,h->instance);cms_out(&o,",\"socket_path\":");cms_string(&o,h->socket_path);cms_out(&o,",\"ownership\":\"%s\",\"executable\":",h->headless?"headless_runtime":"desktop_runtime");cms_string(&o,c->argv && c->argc?c->argv[0]:"test_owner");cms_out(&o,"}");
    int fd=open(h->descriptor,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW,0600);if(fd<0)return false;
    bool ok=o.valid && write(fd,data,o.length)==(ssize_t)o.length && fsync(fd)==0;close(fd);return ok;
}
bool cms_control_start(ConnectedMechanicsAppContext *c) {
    if(c->control_host)return true;
    CmsControlHost *h=calloc(1,sizeof(*h));if(!h)return false;h->server=h->lock_fd=-1;for(size_t i=0;i<4;i++)h->clients[i].fd=-1;
    h->headless=c->control_headless;c->control_host=h;
    const char *socket_root=getenv("CONNECTED_MECHANICS_CONTROL_SOCKET_ROOT");
    if(socket_root!=NULL){if(socket_root[0]!='/' || !private_directory(socket_root))goto failed;}
    else socket_root="/tmp";
    int n=snprintf(h->root,sizeof(h->root),"%s/Control",c->roots.values[CONNECTED_MECHANICS_ROOT_RUNTIME]);
    if(n<0 || (size_t)n>=sizeof(h->root) || !private_directory(h->root))goto failed;
    char lock[1024];n=snprintf(lock,sizeof(lock),"%s/owner.lock",h->root);if(n<0 || (size_t)n>=sizeof(lock))goto failed;
    h->lock_fd=open(lock,O_RDWR|O_CREAT|O_NOFOLLOW,0600);if(h->lock_fd<0 || flock(h->lock_fd,LOCK_EX|LOCK_NB)!=0)goto failed;
    struct stat lock_stat;if(fstat(h->lock_fd,&lock_stat)!=0 || !S_ISREG(lock_stat.st_mode) || lock_stat.st_uid!=getuid() || (lock_stat.st_mode&0077))goto failed;
    n=snprintf(h->descriptor,sizeof(h->descriptor),"%s/endpoint.json",h->root);if(n<0 || (size_t)n>=sizeof(h->descriptor))goto failed;
    /* Lock ownership permits replacement of a stale descriptor from an ended
     * owner. A currently running owner cannot be displaced. */
    (void)unlink(h->descriptor);
    unsigned char random[16];FILE *entropy=fopen("/dev/urandom","rb");if(!entropy)goto failed;
    bool got=fread(random,1,sizeof(random),entropy)==sizeof(random);fclose(entropy);if(!got)goto failed;
    for(size_t i=0;i<sizeof(random);i++)(void)snprintf(h->instance+2*i,3,"%02x",(unsigned)random[i]);
    n=snprintf(h->socket_dir,sizeof(h->socket_dir),"%s/cms-%lu-%s",socket_root,(unsigned long)getuid(),h->instance);
    if(n<0 || (size_t)n>=sizeof(h->socket_dir)){h->socket_dir[0]=0;goto failed;}
    n=snprintf(h->socket_path,sizeof(h->socket_path),"%s/owner.sock",h->socket_dir);
    struct sockaddr_un address;memset(&address,0,sizeof(address));address.sun_family=AF_UNIX;
    if(n<0 || (size_t)n>=sizeof(h->socket_path) || (size_t)n>=sizeof(address.sun_path)){
        h->socket_dir[0]=h->socket_path[0]=0;goto failed;
    }
    if(!private_directory(h->socket_dir)){h->socket_dir[0]=h->socket_path[0]=0;goto failed;}
    h->server=socket(AF_UNIX,SOCK_STREAM,0);if(h->server<0 || !nonblock(h->server))goto failed;
    memcpy(address.sun_path,h->socket_path,strlen(h->socket_path)+1);
    if(bind(h->server,(struct sockaddr *)&address,sizeof(address))!=0 || chmod(h->socket_path,0600)!=0 || listen(h->server,4)!=0 || !cms_artifacts_load(h) || !descriptor_write(c))goto failed;
    return true;
failed:cms_control_stop(c);return false;
}
void cms_control_stop(ConnectedMechanicsAppContext *c) {
    if(!c || !c->control_host)return;CmsControlHost *h=c->control_host;
    if(h->active)cms_job_finish(c,"cancelled","owner closed normally at an accepted boundary");
    for(size_t i=0;i<4;i++)client_close(&h->clients[i]);
    if(h->server>=0)close(h->server);
    if(h->socket_path[0])(void)unlink(h->socket_path);if(h->socket_dir[0])(void)rmdir(h->socket_dir);
    /* Only remove this descriptor when this host owned the lock. */
    if(h->lock_fd>=0){if(h->descriptor[0])(void)unlink(h->descriptor);close(h->lock_fd);}
    for(size_t i=0;i<h->receipt_count;i++)free(h->receipts[i].request);free(h->draft);cms_world2d_draft_clear(h);free(h);c->control_host=NULL;
}
static uint32_t length32(const unsigned char *p){return (uint32_t)p[0]|(uint32_t)p[1]<<8|(uint32_t)p[2]<<16|(uint32_t)p[3]<<24;}
bool cms_control_poll(ConnectedMechanicsAppContext *c) {
    CmsControlHost *h=c->control_host;if(!h)return false;bool changed=false;
    int fd=h->closing?-1:accept(h->server,NULL,NULL);
    if(fd>=0){bool admitted=false;
#ifdef SO_NOSIGPIPE
        int one=1;(void)setsockopt(fd,SOL_SOCKET,SO_NOSIGPIPE,&one,sizeof(one));
#endif
        if(nonblock(fd))for(size_t i=0;i<4;i++)if(h->clients[i].fd<0){h->clients[i].fd=fd;h->clients[i].started_ns=core_time_now_ns();admitted=true;break;}
        if(!admitted)close(fd);
    }
    for(size_t i=0;i<4;i++) {
        CmsClient *v=&h->clients[i];if(v->fd<0)continue;
        if(core_time_now_ns()-v->started_ns>UINT64_C(10000000000)){client_close(v);continue;}
        if(!v->written){
            ssize_t n=recv(v->fd,v->input+v->received,sizeof(v->input)-v->received,0);
            if(n==0){client_close(v);continue;}
            if(n<0 && errno!=EAGAIN && errno!=EWOULDBLOCK){client_close(v);continue;}
            if(n>0)v->received+=(size_t)n;
            if(v->received>=CMS_CTL_HEADER && !v->expected){uint32_t payload=length32(v->input+104);if(payload>CMS_CTL_INPUT){client_close(v);continue;}v->expected=CMS_CTL_HEADER+payload;}
            if(v->expected && v->received>=v->expected){
                CmsOutput o={v->output+4,0,sizeof(v->output)-4,true};cms_control_dispatch(c,v->input,v->received,&o);
                if(!o.valid){client_close(v);continue;}
                uint32_t size=(uint32_t)o.length;for(unsigned b=0;b<4;b++)v->output[b]=(char)(size>>(b*8));v->written=o.length+4;
                if(length32(v->input+4)>=100)changed=true;
            }
        }
        if(v->written){
            int flags=0;
#ifdef MSG_NOSIGNAL
            flags=MSG_NOSIGNAL;
#endif
            ssize_t n=send(v->fd,v->output+v->sent,v->written-v->sent,flags);
            if(n>0)v->sent+=(size_t)n;
            if((n<0 && errno!=EAGAIN && errno!=EWOULDBLOCK) || v->sent==v->written)client_close(v);
        }
    }
    if(!h->closing && cms_job_tick(c))changed=true;return changed;
}
ConnectedMechanicsResult cms_control_run_headless(ConnectedMechanicsAppContext *c) {
    if(!cms_control_start(c))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"local control owner initialization failed");
    while(!c->control_host->closing){(void)cms_control_poll(c);struct timespec delay={0,1000000};(void)nanosleep(&delay,NULL);}
    /* Flush a close receipt, bounded by each client's ordinary ten-second cap. */
    bool pending=true;while(pending){pending=false;for(size_t i=0;i<4;i++)if(c->control_host->clients[i].fd>=0)pending=true;if(pending){(void)cms_control_poll(c);struct timespec delay={0,1000000};(void)nanosleep(&delay,NULL);}}
    return connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP);
}
