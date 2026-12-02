#include "connected_mechanics_sim/worker/scheduled3d.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static unsigned checks;
#define CHECK(x) do{checks++;if(!(x)){fprintf(stderr,"FAIL %d %s\n",__LINE__,#x);exit(1);}}while(0)
int main(void){
 CHECK(!cms_s3_create(2,12));CHECK(!cms_s3_create(1,13));CHECK(!cms_s3_create(1,0));
 for(int enabled=0;enabled<=1;enabled++){
 void *a=cms_s3_create(enabled,12);CHECK(a);char before[16384],after[16384];unsigned char old[32768],now[32768];unsigned contacts=0;
 for(unsigned window=0;window<12;window++){
  CHECK(cms_s3_read(a,before,sizeof(before)));size_t n=cms_s3_checkpoint(a,old,sizeof(old));CHECK(n>0);
  void *b=cms_s3_create(enabled,12);CHECK(b);CmsContact3dSphere sphere;unsigned accepted=99;
  CHECK(cms_s3_state(a,&sphere,&accepted)&&accepted==window);
  CHECK(cms_s3_restore(b,accepted,&sphere,old,n));CHECK(cms_s3_read(b,after,sizeof(after))&&!strcmp(before,after));
  old[0]^=1;CHECK(!cms_s3_restore(b,accepted,&sphere,old,n));old[0]^=1;
  CHECK(!cms_s3_restore(b,accepted+1,&sphere,old,n));
  CHECK(cms_s3_read(b,after,sizeof(after))&&!strcmp(before,after));
  for(int phase=1;phase<=6;phase++){
   CmsContact3dResult result;memset(&result,85,sizeof(result));CmsContact3dResult sentinel=result;
   CHECK(!cms_s3_advance(a,phase,&result));CHECK(!memcmp(&result,&sentinel,sizeof(result)));
   CHECK(cms_s3_read(a,after,sizeof(after))&&!strcmp(before,after));
   CHECK(cms_s3_checkpoint(a,now,sizeof(now))==n&&!memcmp(old,now,n));
  }
  CmsContact3dResult r;CHECK(cms_s3_advance(a,0,&r));contacts+=r.applied;
  CmsContact3dResult other;CHECK(cms_s3_advance(b,0,&other));
  CHECK(cms_s3_read(a,before,sizeof(before))&&cms_s3_read(b,after,sizeof(after))&&!strcmp(before,after));
  size_t m=cms_s3_checkpoint(a,old,sizeof(old));CHECK(cms_s3_checkpoint(b,now,sizeof(now))==m&&!memcmp(old,now,m));cms_s3_destroy(b);
  CHECK(r.enabled==(enabled!=0));CHECK(r.pair_energy_change<=1e-12&&r.momentum_error<=1e-12&&r.angular_error<=1e-12);
 }
 CHECK((contacts>0)==(enabled!=0));CmsContact3dResult r;CHECK(!cms_s3_advance(a,0,&r));cms_s3_destroy(a);
 }
 printf("PASS scheduled3d native joint rollback checks=%u\n",checks);return 0;}
