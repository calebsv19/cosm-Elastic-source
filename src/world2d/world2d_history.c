#include "world2d_contact_internal.h"
#include <math.h>
#include <string.h>
_Static_assert(sizeof(CmsWorld2DContactRecord)==144,"History wire record size");
static bool feature(const CmsWorld2DOwner *w,uint64_t object,uint64_t id,uint64_t kind)
{
    size_t o=cms_world2d_object_index(w,object);if(o==SIZE_MAX)return false;
    if(kind==0)return id==0&&w->objects[o].kind<=CMS_WORLD2D_RIGID_BOX;
    if(w->objects[o].kind<=CMS_WORLD2D_RIGID_BOX)return false;
    if(kind==2){size_t p;return cms_world2d_point_index(w,(CmsWorld2DKey){object,id},&p)&&w->boundary_vertex[p].count>0;}
    if(kind!=1)return false;
    for(size_t i=0;i<w->source.boundary_count;i++)if(w->boundaries[i].object==object&&w->boundaries[i].id==id)return true;
    return false;
}
bool cms_world2d_history_record_valid(const CmsWorld2DOwner *w,const CmsWorld2DContactRecord *r,uint64_t tick)
{
    if(r->tick==0||r->tick>tick||r->sequence==0||r->substeps==0||r->substeps>CMS_WORLD2D_MAX_SUBSTEPS||
       !cms_world2d_collision_pair(w,r->object_a,r->object_b)||!feature(w,r->object_a,r->feature_a,r->feature_kind_a)||!feature(w,r->object_b,r->feature_b,r->feature_kind_b))return false;
    if(!isfinite(r->normal_x)||!isfinite(r->normal_y)||fabs(hypot(r->normal_x,r->normal_y)-1)>1e-12||
       !isfinite(r->normal_impulse_ns)||r->normal_impulse_ns<0||!isfinite(r->tangent_impulse_ns)||!isfinite(r->gap_m)||r->gap_m < -1e-9||r->gap_m>1e-8||
       !isfinite(r->normal_velocity_ms)||!isfinite(r->tangent_velocity_ms)||!isfinite(r->target_velocity_ms)||r->target_velocity_ms<0||!isfinite(r->friction))return false;
    size_t a=cms_world2d_object_index(w,r->object_a),b=cms_world2d_object_index(w,r->object_b);
    return !(w->objects[a].fixed&&w->objects[b].fixed)&&r->friction==fmin(w->objects[a].friction,w->objects[b].friction)&&fabs(r->tangent_impulse_ns)<=r->friction*r->normal_impulse_ns+1e-12;
}
static CmsWorld2DContactRecord observe(const CmsWorld2DOwner *w,const CmsWorld2DRow *row,uint32_t substeps,uint64_t sequence)
{
    CmsWorld2DContactRecord r={.object_a=row->object_a,.object_b=row->object_b,.feature_a=row->feature_a,.feature_b=row->feature_b,
        .tick=w->accepted_tick+1,.sequence=sequence,.substeps=substeps,.feature_kind_a=row->feature_kind_a,.feature_kind_b=row->feature_kind_b,
        .normal_impulse_ns=row->impulse,.tangent_impulse_ns=row->tangent_impulse,.gap_m=row->gap,.target_velocity_ms=row->target,.friction=row->friction};
    for(size_t i=0;i<row->count;i++){
        size_t slot=row->dof[i]/3;unsigned axis=row->dof[i]%3;const CmsWorld2DKinematics *q=&w->candidate[slot];
        double v=axis==0?q->vx:axis==1?q->vy:q->omega;
        r.normal_velocity_ms+=row->normal[i]*v;r.tangent_velocity_ms+=row->tangent[i]*v;
        uint64_t object=slot<w->source.point_count?w->points[slot].key.object:w->objects[slot-w->source.point_count].id;
        if(object==row->object_b){if(axis==0)r.normal_x+=row->normal[i];else if(axis==1)r.normal_y+=row->normal[i];}
    }
    double length=hypot(r.normal_x,r.normal_y);r.normal_x/=length;r.normal_y/=length;return r;
}
CmsWorld2DResult cms_world2d_history_prepare(CmsWorld2DOwner *w,uint32_t substeps)
{
    if(w->source.schema<CMS_WORLD2D_HISTORY_SCHEMA)return CMS_WORLD2D_OK;
    if(w->candidate_contact_count>UINT64_MAX-w->history_state.next)return CMS_WORLD2D_CAPACITY;
    if(!cms_world2d_contact_charge(w,32*(uint64_t)w->candidate_contact_count))return CMS_WORLD2D_WORK_LIMIT;
    for(size_t i=0;i<w->candidate_contact_count;i++){
        CmsWorld2DContactRecord r=observe(w,&w->contacts[i],substeps,w->history_state.next+i);
        if(!cms_world2d_history_record_valid(w,&r,w->accepted_tick+1))return CMS_WORLD2D_NONFINITE;
    }
    return CMS_WORLD2D_OK;
}
void cms_world2d_history_commit(CmsWorld2DOwner *w,uint32_t substeps)
{
    if(w->source.schema<CMS_WORLD2D_HISTORY_SCHEMA)return;
    for(size_t i=0;i<w->candidate_contact_count;i++){
        CmsWorld2DHistoryState *s=&w->history_state;size_t at=(size_t)((s->start+s->count)%CMS_WORLD2D_HISTORY_CAPACITY);
        w->history[at]=observe(w,&w->contacts[i],substeps,s->next++);
        if(s->count<CMS_WORLD2D_HISTORY_CAPACITY)s->count++;else{s->start=(s->start+1)%CMS_WORLD2D_HISTORY_CAPACITY;s->dropped++;}
    }
}
bool cms_world2d_contact_history(const CmsWorld2DOwner *w,CmsWorld2DContactHistory *out)
{
    if(w==NULL||out==NULL||w->frame_active)return false;
    if(w->source.schema<CMS_WORLD2D_HISTORY_SCHEMA){*out=(CmsWorld2DContactHistory){.accepted_tick=w->accepted_tick,.available=false};return true;}
    const CmsWorld2DHistoryState *s=&w->history_state;
    *out=(CmsWorld2DContactHistory){s->count,s->next-s->count,s->next,s->dropped,w->accepted_tick,true};return true;
}
bool cms_world2d_contact_page(const CmsWorld2DOwner *w,size_t offset,CmsWorld2DContactRecord *out,size_t cap,size_t *returned)
{
    if(w==NULL||out==NULL||returned==NULL||w->frame_active||w->source.schema<CMS_WORLD2D_HISTORY_SCHEMA||cap>32||offset>w->history_state.count)return false;
    size_t n=(size_t)w->history_state.count-offset;if(n>cap)n=cap;
    for(size_t i=0;i<n;i++)out[i]=w->history[(w->history_state.start+offset+i)%CMS_WORLD2D_HISTORY_CAPACITY];
    *returned=n;return true;
}
