#include "world2d_contact_internal.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifndef CMS_CHECKPOINT_ABI
#define CMS_CHECKPOINT_ABI "unconfigured"
#endif
/* Trusted local binary64 source/state carrier. Exact canonical source comparison
 * and build/compiler identity bind restore; checksum detects accidental damage.
 * The FNV checksum is not authentication. Host core_pack owns file containment. */
typedef struct Wire {unsigned char *out;const unsigned char *in;size_t at,cap;bool ok;} Wire;
static void integer(Wire *b,uint64_t *v)
{
    if(!b->ok||b->at>b->cap||b->cap-b->at<8){b->ok=false;return;}
    if(b->out!=NULL)for(unsigned i=0;i<8;i++)b->out[b->at+i]=(unsigned char)(*v>>(56U-8U*i));
    else { *v=0;for(unsigned i=0;i<8;i++)*v=(*v<<8)|b->in[b->at+i]; }
    b->at+=8;
}
static void number(Wire *b,double *d)
{
    uint64_t v=0;if(sizeof(double)!=8||DBL_MANT_DIG!=53||DBL_MAX_EXP!=1024){b->ok=false;return;}
    if (b->out != NULL)
      memcpy(&v, d, 8);
    integer(b, &v);
    if (b->out == NULL)
      memcpy(d, &v, 8);
    if(!isfinite(*d))b->ok=false;
}
static void boolean(Wire *b,bool *f)
{ uint64_t v=*f?1U:0U;integer(b,&v);if(v>1U)b->ok=false;if(b->out==NULL)*f=v==1U; }
static void key(Wire *b,CmsWorld2DKey *k){integer(b,&k->object);integer(b,&k->element);}
static uint64_t checksum(const unsigned char *p,size_t n)
{uint64_t h=UINT64_C(14695981039346656037);for(size_t i=0;i<n;i++){h^=p[i];h*=UINT64_C(1099511628211);}return h;}
static bool finish_write(Wire *b)
{uint64_t h=checksum(b->out,b->at);integer(b,&h);return b->ok&&b->at==b->cap;}
static bool checksum_valid(const unsigned char *p,size_t n)
{if(n<8)return false;Wire b={NULL,p,n-8,n,true};uint64_t h=0;integer(&b,&h);return b.ok&&h==checksum(p,n-8);}
static void object(Wire *b,CmsWorld2DObject *o)
{
    integer(b,&o->id);uint64_t kind=(uint64_t)o->kind,group=o->collision_group,mask=o->collision_mask;
    integer(b,&kind);integer(b,&group);integer(b,&mask);boolean(b,&o->fixed);boolean(b,&o->kinematic);
    if(kind>CMS_WORLD2D_SOLID||group>UINT32_MAX||mask>UINT32_MAX)b->ok=false;
    if(b->out==NULL){o->kind=(CmsWorld2DKind)kind;o->collision_group=(uint32_t)group;o->collision_mask=(uint32_t)mask;}
    number(b,&o->friction);number(b,&o->restitution);number(b,&o->radius);number(b,&o->half_width);number(b,&o->half_height);number(b,&o->mass);
    number(b,&o->x);number(b,&o->y);number(b,&o->angle);number(b,&o->vx);number(b,&o->vy);number(b,&o->omega);number(b,&o->force_x_n);number(b,&o->force_y_n);number(b,&o->torque_nm);
}
static void point(Wire *b,CmsWorld2DPoint *p)
{key(b,&p->key);boolean(b,&p->fixed);number(b,&p->x);number(b,&p->y);number(b,&p->vx);number(b,&p->vy);number(b,&p->mass);boolean(b,&p->explicit_rest);number(b,&p->rest_x);number(b,&p->rest_y);number(b,&p->force_x_n);number(b,&p->force_y_n);}
static void boundary(Wire *b,CmsWorld2DBoundary *p)
{integer(b,&p->object);integer(b,&p->id);key(b,&p->a);key(b,&p->b);}
static void constraint(Wire *b,CmsWorld2DConstraint *c)
{
    integer(b,&c->object);integer(b,&c->id);uint64_t kind=(uint64_t)c->kind;integer(b,&kind);
    if (kind > CMS_WORLD2D_NEO_TRIANGLE)
      b->ok = false;
    if (b->out == NULL)
      c->kind = (CmsWorld2DConstraintKind)kind;
    for (size_t i = 0; i < 3; i++)
      key(b, &c->point[i]);
    integer(b, &c->rigid);
    number(b,&c->rest);number(b,&c->stiffness);number(b,&c->damping);number(b,&c->young);number(b,&c->poisson);number(b,&c->thickness);number(b,&c->target_x);number(b,&c->target_y);
}
size_t cms_world2d_source_bytes(const CmsWorld2DDefinition *s)
{return 80+s->object_count*168+s->point_count*104+s->boundary_count*48+s->constraint_count*144;}
bool cms_world2d_source_encode(CmsWorld2DOwner *w)
{
    size_t size=cms_world2d_source_bytes(&w->source);unsigned char *out=w->source_wire;
    memcpy(out,w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?"CMSW2D7\0":w->source.schema==CMS_WORLD2D_HISTORY_SCHEMA?"CMSW2D6\0":w->source.schema==CMS_WORLD2D_SHARED_CAP_SCHEMA?"CMSW2D5\0":"CMSW2D4\0",8);Wire b={out,NULL,8,size,true};
    uint64_t schema=w->source.schema,contacts=w->source.contact_capacity,objects=w->source.object_count,points=w->source.point_count,boundaries=w->source.boundary_count,constraints=w->source.constraint_count;
    integer(&b,&schema);integer(&b,&contacts);integer(&b,&objects);integer(&b,&points);integer(&b,&boundaries);integer(&b,&constraints);
    number(&b,&w->source.gravity_x);number(&b,&w->source.gravity_y);
    for(size_t i=0;i<w->source.object_count;i++)object(&b,&w->objects[i]);
    for(size_t i=0;i<w->source.point_count;i++)point(&b,&w->points[i]);
    for(size_t i=0;i<w->source.boundary_count;i++)boundary(&b,&w->boundaries[i]);
    for(size_t i=0;i<w->source.constraint_count;i++)constraint(&b,&w->constraints[i]);
    return finish_write(&b);
}
bool cms_world2d_source_write(const CmsWorld2DOwner *w,unsigned char *out,size_t cap,size_t *size)
{
  if (w == NULL || out == NULL || size == NULL)
    return false;
  size_t n = cms_world2d_source_bytes(&w->source);
  if (cap < n)
    return false;
  memcpy(out, w->source_wire, n);
  *size = n;
  return true;
}
CmsWorld2DResult cms_world2d_source_read(const unsigned char *data,size_t size,CmsWorld2DOwner **out)
{
    if(data==NULL||out==NULL||size<80||(memcmp(data,"CMSW2D4\0",8)!=0&&memcmp(data,"CMSW2D5\0",8)!=0&&memcmp(data,"CMSW2D6\0",8)!=0&&memcmp(data,"CMSW2D7\0",8)!=0)||!checksum_valid(data,size))return CMS_WORLD2D_INVALID;
    Wire b={NULL,data,8,size,true};uint64_t schema=0,contacts=0,objects=0,points=0,boundaries=0,constraints=0;
    integer(&b,&schema);integer(&b,&contacts);integer(&b,&objects);integer(&b,&points);integer(&b,&boundaries);integer(&b,&constraints);
    if(!b.ok||(schema!=CMS_WORLD2D_SCHEMA&&schema!=CMS_WORLD2D_SHARED_CAP_SCHEMA&&schema!=CMS_WORLD2D_HISTORY_SCHEMA&&schema!=CMS_WORLD2D_LEDGER_SCHEMA)||data[6]!=(unsigned char)('0'+schema))return CMS_WORLD2D_INVALID;
    if(objects>CMS_WORLD2D_MAX_OBJECTS||points>CMS_WORLD2D_MAX_POINTS||boundaries>CMS_WORLD2D_MAX_BOUNDARIES||constraints>CMS_WORLD2D_MAX_CONSTRAINTS||contacts>CMS_WORLD2D_MAX_CONTACTS)return CMS_WORLD2D_CAPACITY;
    CmsWorld2DDefinition s={.schema=(uint32_t)schema,.contact_capacity=(uint32_t)contacts,.object_count=(size_t)objects,.point_count=(size_t)points,.boundary_count=(size_t)boundaries,.constraint_count=(size_t)constraints};
    if(cms_world2d_source_bytes(&s)!=size)return CMS_WORLD2D_INVALID;
    number(&b,&s.gravity_x);number(&b,&s.gravity_y);
    CmsWorld2DObject *o=calloc(objects==0?1:(size_t)objects,sizeof(*o));CmsWorld2DPoint *p=calloc(points==0?1:(size_t)points,sizeof(*p));
    CmsWorld2DBoundary *e=calloc(boundaries==0?1:(size_t)boundaries,sizeof(*e));CmsWorld2DConstraint *c=calloc(constraints==0?1:(size_t)constraints,sizeof(*c));
    if(o==NULL||p==NULL||e==NULL||c==NULL){free(o);free(p);free(e);free(c);return CMS_WORLD2D_ALLOCATION;}
    for (size_t i = 0; i < s.object_count; i++)
      object(&b, &o[i]);
    for (size_t i = 0; i < s.point_count; i++)
      point(&b, &p[i]);
    for (size_t i = 0; i < s.boundary_count; i++)
      boundary(&b, &e[i]);
    for (size_t i = 0; i < s.constraint_count; i++)
      constraint(&b, &c[i]);
    s.objects=o;s.points=p;s.boundaries=e;s.constraints=c;
    CmsWorld2DOwner *candidate=NULL;CmsWorld2DResult r=b.ok&&b.at==size-8?cms_world2d_compile(&s,&candidate):CMS_WORLD2D_INVALID;
    if(r==CMS_WORLD2D_OK&&memcmp(candidate->source_wire,data,size)!=0){cms_world2d_destroy(candidate);r=CMS_WORLD2D_INVALID;}
    free(o);free(p);free(e);free(c);if(r==CMS_WORLD2D_OK)*out=candidate;return r;
}
bool cms_world2d_checkpoint_identity(const CmsWorld2DOwner *w,const char *model,unsigned char *p)
{
    if(w==NULL||model==NULL||p==NULL)return false;
    size_t m=strlen(model);if(m>32)return false;
    memset(p,0,232);memcpy(p,w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?"CMSW2C7\0":w->source.schema==CMS_WORLD2D_HISTORY_SCHEMA?"CMSW2C6\0":"CMSW2C5\0",8);
    const char *abi=CMS_CHECKPOINT_ABI,*compiler=__VERSION__;
    size_t a=strlen(abi),c=strlen(compiler);if(a>64)a=64;if(c>128)c=128;
    memcpy(p+8,abi,a);memcpy(p+72,compiler,c);memcpy(p+200,model,m);return true;
}
static void kinematics(Wire *b,CmsWorld2DKinematics *s)
{number(b,&s->x);number(b,&s->y);number(b,&s->angle);number(b,&s->vx);number(b,&s->vy);number(b,&s->omega);}
/* Discovery uses only compiled geometry and the shared reserved scratch rows.
 * A local owner view prevents attempt/count telemetry mutation on capture/restore.
 * Accepted state, source buffers, reactions and ledger fields are never borrowed
 * as discovery output. No allocation or material/constraint solve is performed. */
static bool contact_geometry_valid(const CmsWorld2DOwner *w,CmsWorld2DKinematics *q)
{
    if(!w->contact_enabled)return true;
    CmsWorld2DOwner view=*w;view.candidate=q;view.attempted_work=0;view.work_limit=UINT64_MAX;
    if(cms_world2d_contact_discover(&view)!=CMS_WORLD2D_OK)return false;
    for(size_t i=0;i<view.candidate_contact_count;i++)if(view.contacts[i].gap < -1e-9)return false;
    return true;
}
static void history_record(Wire *b,CmsWorld2DContactRecord *r)
{
    integer(b,&r->object_a);integer(b,&r->object_b);integer(b,&r->feature_a);integer(b,&r->feature_b);
    integer(b,&r->tick);integer(b,&r->sequence);integer(b,&r->substeps);integer(b,&r->feature_kind_a);integer(b,&r->feature_kind_b);
    number(b,&r->normal_x);number(b,&r->normal_y);number(b,&r->normal_impulse_ns);number(b,&r->tangent_impulse_ns);number(b,&r->gap_m);
    number(b,&r->normal_velocity_ms);number(b,&r->tangent_velocity_ms);number(b,&r->target_velocity_ms);number(b,&r->friction);
}
static void history_write(Wire *b,const CmsWorld2DOwner *w)
{
    if(w->source.schema<CMS_WORLD2D_HISTORY_SCHEMA)return;
    uint64_t count=w->history_state.count,next=w->history_state.next,dropped=w->history_state.dropped,reserved=0;
    integer(b,&count);integer(b,&next);integer(b,&dropped);integer(b,&reserved);
    for(size_t i=0;i<CMS_WORLD2D_HISTORY_CAPACITY;i++){
        CmsWorld2DContactRecord r={0};if(i<count)r=w->history[(w->history_state.start+i)%CMS_WORLD2D_HISTORY_CAPACITY];history_record(b,&r);
    }
}
static bool history_read(Wire *b,CmsWorld2DOwner *w,uint64_t tick,CmsWorld2DHistoryState *s)
{
    if(w->source.schema<CMS_WORLD2D_HISTORY_SCHEMA)return true;
    uint64_t reserved=0;integer(b,&s->count);integer(b,&s->next);integer(b,&s->dropped);integer(b,&reserved);s->start=0;
    if(!b->ok||reserved!=0||s->count>CMS_WORLD2D_HISTORY_CAPACITY||(s->dropped>0&&s->count!=CMS_WORLD2D_HISTORY_CAPACITY)||s->next==0||s->dropped>UINT64_MAX-s->count||s->next-1!=s->dropped+s->count)return false;
    uint64_t previous=0;
    for(size_t i=0;i<CMS_WORLD2D_HISTORY_CAPACITY;i++){
        CmsWorld2DContactRecord *r=&w->history_rollback[i];memset(r,0,sizeof(*r));history_record(b,r);
        if(!b->ok)return false;
        if(i<s->count){
          if (r->sequence != s->next - s->count + i || r->tick < previous ||
              !cms_world2d_history_record_valid(w, r, tick))
            return false;
          previous = r->tick;
        }else{CmsWorld2DContactRecord zero={0};if(memcmp(r,&zero,sizeof(zero))!=0)return false;}
    }
    return true;
}
static void ledger_wire(Wire *b,CmsWorld2DObjectLedger *l)
{
    number(b,&l->external_work_j);number(b,&l->damping_loss_j);number(b,&l->contact_loss_j);
    number(b,&l->exact_work_j);number(b,&l->integration_defect_j);
}
bool cms_world2d_checkpoint_write(CmsWorld2DOwner *w,unsigned char *out,size_t cap,size_t *size)
{
    if(w==NULL||w->frame_active||out==NULL||size==NULL||cap<w->storage.checkpoint_payload_bytes)return false;
    if(!contact_geometry_valid(w,w->accepted))return false;
    CmsWorld2DReport r;if(!cms_world2d_report(w,&r)||!r.energy_available||!isfinite(r.mechanical_j))return false;
    size_t n=w->storage.checkpoint_payload_bytes;unsigned char *p=w->checkpoint_wire;if(!cms_world2d_checkpoint_identity(w,cms_world2d_model(w),p))return false;
    Wire b={p,NULL,232,n,true};uint64_t source_bytes=cms_world2d_source_bytes(&w->source),slots=w->source.point_count+w->source.object_count,tick=w->accepted_tick;
    integer(&b,&source_bytes);integer(&b,&slots);integer(&b,&tick);number(&b,&w->accepted_time);number(&b,&w->damping_loss_j);number(&b,&w->integration_defect_j);number(&b,&w->external_work_j);number(&b,&w->contact_loss_j);integer(&b,&w->contact_count);
    if (!b.ok || source_bytes > b.cap - b.at)
      return false;
    memcpy(p + b.at, w->source_wire, (size_t)source_bytes);
    b.at += (size_t)source_bytes;
    for(size_t i=0;i<(size_t)slots;i++) {CmsWorld2DKinematics v=w->accepted[i];kinematics(&b,&v);}
    for(size_t i=0;i<w->source.object_count;i++)for(size_t j=0;j<3;j++){double v=w->body_impulse[i][j];number(&b,&v);}
    history_write(&b,w);
    if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA)for(size_t i=0;i<w->source.object_count;i++){CmsWorld2DObjectLedger l=w->ledger[i];ledger_wire(&b,&l);}
    if (!finish_write(&b))
      return false;
    memcpy(out, p, n);
    *size = n;
    return true;
}
bool cms_world2d_checkpoint_restore(CmsWorld2DOwner *w,const unsigned char *p,size_t n)
{
    if(w==NULL||w->frame_active||p==NULL||n!=w->storage.checkpoint_payload_bytes||!checksum_valid(p,n))return false;
    unsigned char identity[232];if(!cms_world2d_checkpoint_identity(w,cms_world2d_model(w),identity))return false;if(memcmp(p,identity,sizeof(identity))!=0)return false;
    Wire b={NULL,p,232,n,true};uint64_t source_bytes=0,slots=0,tick=0,contacts=0;double time=0,loss=0,defect=0,work=0,contact_loss=0;
    integer(&b,&source_bytes);integer(&b,&slots);integer(&b,&tick);number(&b,&time);number(&b,&loss);number(&b,&defect);number(&b,&work);number(&b,&contact_loss);integer(&b,&contacts);
    if(!b.ok||contacts>w->source.contact_capacity||source_bytes!=cms_world2d_source_bytes(&w->source)||slots!=w->source.point_count+w->source.object_count||tick==UINT64_MAX||time!=(double)tick/120.0||loss<0.0||source_bytes>b.cap-b.at||memcmp(p+b.at,w->source_wire,(size_t)source_bytes)!=0)return false;
    b.at+=(size_t)source_bytes;
    for(size_t i=0;i<(size_t)slots;i++)kinematics(&b,&w->candidate[i]);
    for(size_t i=0;i<w->source.object_count;i++)for(size_t j=0;j<3;j++)number(&b,&w->candidate_body_impulse[i][j]);
    CmsWorld2DHistoryState history={0};if(!history_read(&b,w,tick,&history))return false;
    if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA)for(size_t i=0;i<w->source.object_count;i++)ledger_wire(&b,&w->candidate_ledger[i]);
    if(!b.ok||b.at!=n-8)return false;
    /* Fixed source anchors cannot acquire a forged pose/velocity via restore. */
    for(size_t i=0;i<w->source.point_count;i++)if(w->points[i].fixed) {
        const CmsWorld2DKinematics *s=&w->candidate[i];const CmsWorld2DPoint *r=&w->points[i];
        if(s->x!=r->x||s->y!=r->y||s->vx!=0.0||s->vy!=0.0)return false;
    }
    for(size_t i=0;i<w->source.object_count;i++)if(w->objects[i].fixed) {
        const CmsWorld2DKinematics *s=&w->candidate[w->source.point_count+i];const CmsWorld2DObject *r=&w->objects[i];
        if(s->x!=r->x||s->y!=r->y||s->angle!=r->angle||s->vx!=0.0||s->vy!=0.0||s->omega!=0.0)return false;
    }
    for(size_t i=0;i<w->source.object_count;i++)if(w->objects[i].kinematic) {
        const CmsWorld2DKinematics *s=&w->candidate[w->source.point_count+i];const CmsWorld2DObject *r=&w->objects[i];
        if(s->vx!=r->vx||s->vy!=r->vy||s->omega!=r->omega||
           fabs(s->x-r->x-r->vx*time)>1e-9*(1+fabs(s->x))||fabs(s->y-r->y-r->vy*time)>1e-9*(1+fabs(s->y))||
           fabs(s->angle-r->angle-r->omega*time)>1e-9*(1+fabs(s->angle)))return false;
    }
    CmsWorld2DOwner view=*w;view.accepted=w->candidate;CmsWorld2DReport report;
    if(!cms_world2d_report(&view,&report)||!report.energy_available||!isfinite(report.mechanical_j))return false;
    if(cms_world2d_exact_residual(w,w->candidate,false)>1e-9||cms_world2d_exact_residual(w,w->candidate,true)>1e-9)return false;
    if(!contact_geometry_valid(w,w->candidate))return false;
    double residual=report.mechanical_j+loss+contact_loss-work-w->initial_mechanical_j-defect;
    if(!isfinite(residual)||fabs(residual)>1e-9*(1+fabs(report.mechanical_j)+fabs(loss)+fabs(contact_loss)+fabs(w->initial_mechanical_j)+fabs(defect)))return false;
    if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA&&!cms_world2d_ledger_valid(w,w->candidate,w->candidate_ledger,work,loss,contact_loss,defect))return false;
    if(w->source.schema>=CMS_WORLD2D_HISTORY_SCHEMA){memcpy(w->history,w->history_rollback,CMS_WORLD2D_HISTORY_CAPACITY*sizeof(*w->history));w->history_state=history;}
    memcpy(w->accepted,w->candidate,w->storage.state_bytes);w->accepted_tick=tick;w->accepted_time=time;w->damping_loss_j=loss;w->integration_defect_j=defect;w->external_work_j=work;w->contact_loss_j=contact_loss;w->contact_count=contacts;
    memcpy(w->body_impulse,w->candidate_body_impulse,sizeof(w->body_impulse));
    memcpy(w->ledger,w->candidate_ledger,sizeof(w->ledger));
    memcpy(w->rollback,w->accepted,w->storage.state_bytes);return true;
}

/* Restart admission compiles the embedded canonical source, then invokes the
 * same complete state validator used by same-source restore. No live owner is
 * replaced here; output remains untouched on every failure. */
CmsWorld2DResult cms_world2d_checkpoint_open(const unsigned char *p,size_t n,CmsWorld2DOwner **out)
{
    if(p==NULL||out==NULL||n<312||!checksum_valid(p,n))return CMS_WORLD2D_INVALID;
    CmsWorld2DOwner profile={0};unsigned char identity[232];if(!cms_world2d_checkpoint_identity(&profile,cms_world2d_model(&profile),identity))return CMS_WORLD2D_INVALID;
    /* Build prefix before compilation; complete source-selected model checked by restore. */
    if(memcmp(p,"CMSW2C6\0",8)==0)memcpy(identity,"CMSW2C6\0",8);
    if(memcmp(p,"CMSW2C7\0",8)==0)memcpy(identity,"CMSW2C7\0",8);
    if(memcmp(p,identity,200)!=0)return CMS_WORLD2D_INVALID;
    Wire b={NULL,p,232,n,true};uint64_t source_bytes=0;integer(&b,&source_bytes);
    if(!b.ok||source_bytes>n-312)return CMS_WORLD2D_INVALID;
    CmsWorld2DOwner *candidate=NULL;
    CmsWorld2DResult result=cms_world2d_source_read(p+304,(size_t)source_bytes,&candidate);
    if(result!=CMS_WORLD2D_OK)return result;
    if(!cms_world2d_checkpoint_restore(candidate,p,n)){cms_world2d_destroy(candidate);return CMS_WORLD2D_INVALID;}
    *out=candidate;return CMS_WORLD2D_OK;
}

size_t cms_world2d_source_size(const CmsWorld2DOwner *w)
{return w==NULL?0:cms_world2d_source_bytes(&w->source);}
bool cms_world2d_source_range(const CmsWorld2DOwner *w,size_t offset,unsigned char *out,size_t cap,size_t *size)
{
  if (w == NULL || out == NULL || size == NULL)
    return false;
  size_t n = cms_world2d_source_size(w);
  if (offset > n)
    return false;
  size_t count = n - offset;
  if (count > cap)
    count = cap;
  memcpy(out, w->source_wire + offset, count);
  *size = count;
  return true;
}
