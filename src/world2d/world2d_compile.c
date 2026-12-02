#include "world2d_internal.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static int compare_u64(uint64_t a, uint64_t b) { return a < b ? -1 : a > b ? 1 : 0; }
static int compare_object(const void *a, const void *b)
{ return compare_u64(((const CmsWorld2DObject *)a)->id, ((const CmsWorld2DObject *)b)->id); }
static int compare_key(CmsWorld2DKey a, CmsWorld2DKey b)
{ int c = compare_u64(a.object,b.object); return c != 0 ? c : compare_u64(a.element,b.element); }
static int compare_point(const void *a, const void *b)
{ return compare_key(((const CmsWorld2DPoint *)a)->key,((const CmsWorld2DPoint *)b)->key); }
static int compare_boundary(const void *a, const void *b)
{
    const CmsWorld2DBoundary *x=a,*y=b;
    int c=compare_u64(x->object,y->object); return c != 0 ? c : compare_u64(x->id,y->id);
}
static int compare_constraint(const void *a, const void *b)
{
    const CmsWorld2DConstraint *x=a,*y=b;
    int c=compare_u64(x->object,y->object); return c != 0 ? c : compare_u64(x->id,y->id);
}
static bool rigid_kind(CmsWorld2DKind k)
{ return k == CMS_WORLD2D_RIGID_DISC || k == CMS_WORLD2D_RIGID_BOX; }
size_t cms_world2d_object_index(const CmsWorld2DOwner *w,uint64_t id)
{
    size_t lo=0,hi=w->source.object_count;
    while(lo<hi) { size_t m=lo+(hi-lo)/2; if(w->objects[m].id<id)lo=m+1;else hi=m; }
    return lo<w->source.object_count && w->objects[lo].id==id ? lo : SIZE_MAX;
}
bool cms_world2d_point_index(const CmsWorld2DOwner *w,CmsWorld2DKey key,size_t *index)
{
    if(w==NULL || index==NULL)return false;
    size_t lo=0,hi=w->source.point_count;
    while(lo<hi) { size_t m=lo+(hi-lo)/2; if(compare_key(w->points[m].key,key)<0)lo=m+1;else hi=m; }
    if(lo>=w->source.point_count || compare_key(w->points[lo].key,key)!=0)return false;
    *index=lo;return true;
}
/* Round every range to max_align_t so all typed views are correctly aligned. */
static size_t aligned(size_t n)
{ size_t a=_Alignof(max_align_t);return (n+a-1)/a*a; }
static void *take(unsigned char **cursor,size_t n)
{ void *p=*cursor;*cursor+=aligned(n);return p; }
static bool finite_object(const CmsWorld2DObject *o)
{
    return isfinite(o->friction)&&o->friction>=0.0&&o->friction<=2.0 &&
      isfinite(o->restitution)&&o->restitution>=0.0&&o->restitution<=1.0 &&
      isfinite(o->radius)&&o->radius>0.0 && isfinite(o->half_width)&&o->half_width>=0.0 &&
      isfinite(o->half_height)&&o->half_height>=0.0 && isfinite(o->mass)&&o->mass>0.0 &&
      isfinite(o->force_x_n)&&isfinite(o->force_y_n)&&isfinite(o->torque_nm)&&isfinite(o->x)&&isfinite(o->y)&&isfinite(o->angle)&&isfinite(o->vx)&&isfinite(o->vy)&&isfinite(o->omega);
}
static CmsWorld2DResult validate(CmsWorld2DOwner *w)
{
    for(size_t i=0;i<w->source.object_count;i++) {
        const CmsWorld2DObject *o=&w->objects[i];
        if(o->id==0 || (i>0&&o->id==w->objects[i-1].id) || !finite_object(o))return CMS_WORLD2D_INVALID;
        if(o->kind<CMS_WORLD2D_RIGID_DISC||o->kind>CMS_WORLD2D_SOLID)return CMS_WORLD2D_INVALID;
        if(o->kind==CMS_WORLD2D_RIGID_BOX&&(o->half_width<=0.0||o->half_height<=0.0))return CMS_WORLD2D_INVALID;
        if(!rigid_kind(o->kind) && (o->restitution!=0.0 || o->fixed))return CMS_WORLD2D_INVALID;
        if(o->fixed&&o->kinematic)return CMS_WORLD2D_INVALID;
        if(!rigid_kind(o->kind)&&(o->kinematic||o->force_x_n!=0.0||o->force_y_n!=0.0||o->torque_nm!=0.0))return CMS_WORLD2D_INVALID;
        if(o->fixed && (o->vx!=0.0||o->vy!=0.0||o->omega!=0.0))return CMS_WORLD2D_INVALID;
    }
    size_t point_counts[CMS_WORLD2D_MAX_OBJECTS]={0};
    double point_masses[CMS_WORLD2D_MAX_OBJECTS]={0};
    for(size_t i=0;i<w->source.point_count;i++) {
        const CmsWorld2DPoint *p=&w->points[i];size_t o=cms_world2d_object_index(w,p->key.object);
        if(o==SIZE_MAX||rigid_kind(w->objects[o].kind))return CMS_WORLD2D_REFERENCE;
        if(p->key.element==0||(i>0&&compare_key(p->key,w->points[i-1].key)==0)||!isfinite(p->mass)||p->mass<=0.0||
           !isfinite(p->x)||!isfinite(p->y)||!isfinite(p->vx)||!isfinite(p->vy)||!isfinite(p->rest_x)||!isfinite(p->rest_y)||!isfinite(p->force_x_n)||!isfinite(p->force_y_n)||
           (p->fixed&&(p->vx!=0.0||p->vy!=0.0)))return CMS_WORLD2D_INVALID;
        point_counts[o]++;point_masses[o]+=p->mass;
    }
    for(size_t i=0;i<w->source.object_count;i++)if(!rigid_kind(w->objects[i].kind)) {
        if(point_counts[i]==0)return CMS_WORLD2D_REFERENCE;
        if(!isfinite(point_masses[i])||fabs(point_masses[i]-w->objects[i].mass)>1e-10*w->objects[i].mass)return CMS_WORLD2D_INVALID;
    }
    for(size_t i=0;i<w->source.boundary_count;i++) {
        const CmsWorld2DBoundary *e=&w->boundaries[i];size_t a,b;
        if(e->id==0||(i>0&&compare_boundary(e,&w->boundaries[i-1])==0))return CMS_WORLD2D_INVALID;
        if(e->a.object!=e->object||e->b.object!=e->object||!cms_world2d_point_index(w,e->a,&a)||
           !cms_world2d_point_index(w,e->b,&b)||a==b)return CMS_WORLD2D_REFERENCE;
        if(hypot(w->points[a].x-w->points[b].x,w->points[a].y-w->points[b].y)<=1e-9)return CMS_WORLD2D_INVALID;
    }
    for(size_t i=0;i<w->source.constraint_count;i++) {
        const CmsWorld2DConstraint *c=&w->constraints[i];CmsWorld2DCompiledConstraint *r=&w->compiled[i];
        if(c->id==0||(i>0&&compare_constraint(c,&w->constraints[i-1])==0)||
           c->kind<CMS_WORLD2D_EDGE||c->kind>CMS_WORLD2D_NEO_TRIANGLE)return CMS_WORLD2D_INVALID;
        if(!isfinite(c->rest)||!isfinite(c->stiffness)||!isfinite(c->damping)||!isfinite(c->young)||
           !isfinite(c->poisson)||!isfinite(c->thickness)||!isfinite(c->target_x)||!isfinite(c->target_y))return CMS_WORLD2D_INVALID;
        size_t n=c->kind==CMS_WORLD2D_PIN||c->kind==CMS_WORLD2D_ATTACHMENT?1U:
          c->kind==CMS_WORLD2D_BEND||(c->kind==CMS_WORLD2D_TRIANGLE||c->kind==CMS_WORLD2D_NEO_TRIANGLE)?3U:2U;
        for(size_t j=0;j<n;j++) {
            if(c->point[j].object!=c->object||!cms_world2d_point_index(w,c->point[j],&r->point[j]))return CMS_WORLD2D_REFERENCE;
            for(size_t k=0;k<j;k++)if(r->point[j]==r->point[k])return CMS_WORLD2D_INVALID;
        }
        if(c->kind==CMS_WORLD2D_EDGE||c->kind==CMS_WORLD2D_TENSION||c->kind==CMS_WORLD2D_BEND) {
            if(c->stiffness<=0.0||c->damping<0.0||(c->kind!=CMS_WORLD2D_BEND&&c->rest<=0.0))return CMS_WORLD2D_INVALID;
        }
        if(c->kind==CMS_WORLD2D_TRIANGLE||c->kind==CMS_WORLD2D_NEO_TRIANGLE) {
            if(c->kind==CMS_WORLD2D_NEO_TRIANGLE&&c->poisson<0.0)return CMS_WORLD2D_INVALID;
            if(c->young<=0.0||c->thickness<=0.0||c->poisson<=-1.0||c->poisson>=0.5||c->damping<0.0)return CMS_WORLD2D_INVALID;
            const CmsWorld2DPoint *a=&w->points[r->point[0]],*b=&w->points[r->point[1]],*d=&w->points[r->point[2]];
            double ax=a->explicit_rest?a->rest_x:a->x,ay=a->explicit_rest?a->rest_y:a->y;
            double bx=b->explicit_rest?b->rest_x:b->x,by=b->explicit_rest?b->rest_y:b->y;
            double dx=d->explicit_rest?d->rest_x:d->x,dy=d->explicit_rest?d->rest_y:d->y;
            double xx=bx-ax,xy=dx-ax,yx=by-ay,yy=dy-ay,det=xx*yy-xy*yx;
            if(!isfinite(det)||det<=1e-12)return CMS_WORLD2D_INVALID;
            r->inverse_rest[0]=yy/det;r->inverse_rest[1]=-xy/det;
            r->inverse_rest[2]=-yx/det;r->inverse_rest[3]=xx/det;r->rest_area=det*0.5;
        }
        if(c->kind==CMS_WORLD2D_ATTACHMENT) {
            r->rigid=cms_world2d_object_index(w,c->rigid);
            if(r->rigid==SIZE_MAX||!rigid_kind(w->objects[r->rigid].kind))return CMS_WORLD2D_REFERENCE;
        } else if(c->rigid!=0)return CMS_WORLD2D_INVALID;
    }
    return CMS_WORLD2D_OK;
}
static CmsWorld2DResult compile_vertices(CmsWorld2DOwner *w)
{
    if(w->source.schema<CMS_WORLD2D_SHARED_CAP_SCHEMA)return CMS_WORLD2D_OK;
    for(size_t e=0;e<w->source.boundary_count;e++) {
        size_t index[2];if(!cms_world2d_point_index(w,w->boundaries[e].a,&index[0])||!cms_world2d_point_index(w,w->boundaries[e].b,&index[1]))return CMS_WORLD2D_REFERENCE;
        for(unsigned side=0;side<2;side++) {
            CmsWorld2DBoundaryVertex *v=&w->boundary_vertex[index[side]];size_t other=index[1-side];
            for(unsigned k=0;k<v->count;k++)if(v->neighbor[k]==other)return CMS_WORLD2D_INVALID;
            if(v->count==2)return CMS_WORLD2D_UNSUPPORTED;
            v->neighbor[v->count++]=other;
            if(v->count==2&&v->neighbor[0]>v->neighbor[1]){size_t q=v->neighbor[0];v->neighbor[0]=v->neighbor[1];v->neighbor[1]=q;}
        }
    }
    return CMS_WORLD2D_OK;
}
CmsWorld2DResult cms_world2d_compile(const CmsWorld2DDefinition *s,CmsWorld2DOwner **out)
{
    if(s==NULL||out==NULL||(s->schema!=CMS_WORLD2D_SCHEMA&&s->schema!=CMS_WORLD2D_SHARED_CAP_SCHEMA&&s->schema!=CMS_WORLD2D_HISTORY_SCHEMA&&s->schema!=CMS_WORLD2D_LEDGER_SCHEMA)||s->object_count==0||
       !isfinite(s->gravity_x)||!isfinite(s->gravity_y))return CMS_WORLD2D_INVALID;
    if(s->object_count>CMS_WORLD2D_MAX_OBJECTS||s->point_count>CMS_WORLD2D_MAX_POINTS||
       s->constraint_count>CMS_WORLD2D_MAX_CONSTRAINTS||s->boundary_count>CMS_WORLD2D_MAX_BOUNDARIES||
       s->contact_capacity>CMS_WORLD2D_MAX_CONTACTS||s->contact_capacity==0)return CMS_WORLD2D_CAPACITY;
    if(s->objects==NULL||(s->point_count>0&&s->points==NULL)||(s->boundary_count>0&&s->boundaries==NULL)||
       (s->constraint_count>0&&s->constraints==NULL))return CMS_WORLD2D_INVALID;
    size_t rigid=0,soft=0;
    for(size_t i=0;i<s->object_count;i++) {if(rigid_kind(s->objects[i].kind))rigid++;else soft++;}
    if(rigid>CMS_WORLD2D_MAX_RIGID||soft>CMS_WORLD2D_MAX_SOFT)return CMS_WORLD2D_CAPACITY;
    size_t dofs=s->point_count*2+rigid*3,slots=s->point_count+s->object_count;
    size_t ob=s->object_count*sizeof(CmsWorld2DObject),pb=s->point_count*sizeof(CmsWorld2DPoint),
      eb=s->boundary_count*sizeof(CmsWorld2DBoundary),cb=s->constraint_count*sizeof(CmsWorld2DConstraint),
      gb=s->constraint_count*sizeof(CmsWorld2DCompiledConstraint),sb=slots*sizeof(CmsWorld2DKinematics),
      ab=s->schema>=CMS_WORLD2D_SHARED_CAP_SCHEMA?s->point_count*sizeof(CmsWorld2DBoundaryVertex):0,
      vb=dofs*10*sizeof(double),rb=(size_t)s->contact_capacity*sizeof(CmsWorld2DRow);
    size_t hb=s->schema>=CMS_WORLD2D_HISTORY_SCHEMA?CMS_WORLD2D_HISTORY_CAPACITY*sizeof(CmsWorld2DContactRecord):0;
    size_t source_wire_bytes=cms_world2d_source_bytes(s),checkpoint_bytes=312+source_wire_bytes+sb+24*s->object_count+(s->schema==CMS_WORLD2D_LEDGER_SCHEMA?40*s->object_count:0)+(hb?32+hb:0);
    size_t bytes=aligned(source_wire_bytes)+aligned(checkpoint_bytes)+aligned(sizeof(CmsWorld2DOwner))+aligned(ob)+aligned(pb)+aligned(eb)+aligned(cb)+aligned(gb)+aligned(ab)+
      3*aligned(sb)+aligned(vb)+aligned(rb)+2*aligned(hb);
    CmsWorld2DOwner *w=calloc(1,bytes);if(w==NULL)return CMS_WORLD2D_ALLOCATION;
    w->source=*s;w->storage=(CmsWorld2DStorage){ob+pb+eb+cb+source_wire_bytes,sb,2*sb+sizeof(CmsWorld2DFrameSnapshot)+hb,gb+ab+vb+rb+checkpoint_bytes,bytes,
      checkpoint_bytes,(size_t)s->contact_capacity+s->constraint_count,dofs,rigid,soft};
    unsigned char *p=(unsigned char *)w+aligned(sizeof(*w));
    w->objects=take(&p,ob);w->points=take(&p,pb);w->boundaries=take(&p,eb);w->constraints=take(&p,cb);
    w->boundary_vertex=take(&p,ab);w->compiled=take(&p,gb);w->accepted=take(&p,sb);w->candidate=take(&p,sb);w->rollback=take(&p,sb);
    w->vectors=take(&p,vb);w->contacts=take(&p,rb);
    w->history=take(&p,hb);w->history_rollback=take(&p,hb);w->history_state.next=1;
    w->source_wire=take(&p,source_wire_bytes);w->checkpoint_wire=take(&p,checkpoint_bytes);
    memcpy(w->objects,s->objects,ob);if(pb>0)memcpy(w->points,s->points,pb);
    if (eb > 0)
      memcpy(w->boundaries, s->boundaries, eb);
    if (cb > 0)
      memcpy(w->constraints, s->constraints, cb);
    qsort(w->objects,s->object_count,sizeof(*w->objects),compare_object);
    qsort(w->points,s->point_count,sizeof(*w->points),compare_point);
    qsort(w->boundaries,s->boundary_count,sizeof(*w->boundaries),compare_boundary);
    qsort(w->constraints,s->constraint_count,sizeof(*w->constraints),compare_constraint);
    w->source.objects=w->objects;w->source.points=w->points;w->source.boundaries=w->boundaries;w->source.constraints=w->constraints;
    CmsWorld2DResult result=validate(w);if(result!=CMS_WORLD2D_OK){free(w);return result;}
    result=compile_vertices(w);if(result!=CMS_WORLD2D_OK){free(w);return result;}
    for(size_t i=0;i<s->point_count;i++) {
        const CmsWorld2DPoint *v=&w->points[i];w->accepted[i]=(CmsWorld2DKinematics){v->x,v->y,0,v->vx,v->vy,0};
    }
    for(size_t i=0;i<s->object_count;i++) {
        const CmsWorld2DObject *v=&w->objects[i];w->accepted[s->point_count+i]=(CmsWorld2DKinematics){v->x,v->y,v->angle,v->vx,v->vy,v->omega};
    }
    memcpy(w->candidate,w->accepted,sb);memcpy(w->rollback,w->accepted,sb);
    if(cms_world2d_exact_residual(w,w->accepted,false)>1e-9||cms_world2d_exact_residual(w,w->accepted,true)>1e-9){free(w);return CMS_WORLD2D_INVALID;}
    if(!cms_world2d_source_encode(w)){free(w);return CMS_WORLD2D_INVALID;}
    if(!cms_world2d_material_supported(w)){free(w);return CMS_WORLD2D_UNSUPPORTED;}
    CmsWorld2DReport initial;(void)cms_world2d_report(w,&initial);
    if(!initial.energy_available||!isfinite(initial.mechanical_j)){free(w);return CMS_WORLD2D_INVALID;}
    w->initial_mechanical_j=initial.mechanical_j;
    if(s->schema==CMS_WORLD2D_LEDGER_SCHEMA&&!cms_world2d_object_energies(w,w->accepted,w->initial_object_energy)){free(w);return CMS_WORLD2D_INVALID;}
    for(size_t i=0;i<s->object_count;i++)for(size_t j=i+1;j<s->object_count;j++)if(cms_world2d_collision_pair(w,w->objects[i].id,w->objects[j].id))w->contact_enabled=true;
    *out=w;return CMS_WORLD2D_OK;
}
CmsWorld2DResult cms_world2d_replace(const CmsWorld2DDefinition *s,CmsWorld2DOwner **owner)
{
    if(owner==NULL||(*owner!=NULL&&(*owner)->frame_active))return CMS_WORLD2D_INVALID;
    CmsWorld2DOwner *next=NULL;CmsWorld2DResult r=cms_world2d_compile(s,&next);
    if(r!=CMS_WORLD2D_OK)return r;
    CmsWorld2DOwner *old=*owner;*owner=next;cms_world2d_destroy(old);return CMS_WORLD2D_OK;
}
void cms_world2d_destroy(CmsWorld2DOwner *w){free(w);}
const char *cms_world2d_model(const CmsWorld2DOwner *w)
{return w==NULL?NULL:w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?"world2d-verlet-contact/v8":w->source.schema==CMS_WORLD2D_HISTORY_SCHEMA?"world2d-verlet-contact/v7":w->source.schema==CMS_WORLD2D_SHARED_CAP_SCHEMA?"world2d-verlet-contact/v6":"world2d-verlet-contact/v5";}
const CmsWorld2DDefinition *cms_world2d_definition(const CmsWorld2DOwner *w){return w==NULL?NULL:&w->source;}
const CmsWorld2DStorage *cms_world2d_storage(const CmsWorld2DOwner *w){return w==NULL?NULL:&w->storage;}
bool cms_world2d_collision_pair(const CmsWorld2DOwner *w,uint64_t a,uint64_t b)
{
    if(w==NULL||a==b)return false;
    size_t i=cms_world2d_object_index(w,a),j=cms_world2d_object_index(w,b);
    if(i==SIZE_MAX||j==SIZE_MAX)return false;
    return (w->objects[i].collision_group&w->objects[j].collision_mask)!=0 &&
      (w->objects[j].collision_group&w->objects[i].collision_mask)!=0;
}
