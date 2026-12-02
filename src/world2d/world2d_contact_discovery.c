#include "world2d_contact_internal.h"
#include <float.h>
#include <math.h>
#include <string.h>
typedef struct Bounds {double x0,y0,x1,y1;} Bounds;
typedef struct VertexBasis {double x[2],y[2];} VertexBasis;
typedef struct VertexBasisCache {VertexBasis *basis;uint64_t *ready;size_t words;bool initialized;} VertexBasisCache;
/* Candidate coordinates and compiled neighborhoods are immutable throughout
 * discovery. Preserve force/velocity-ledger slots and B capsule bounds. This
 * optional cache dies before position ranges, exact projection or velocity
 * effective masses reuse the same arena. Insufficient scratch keeps old work. */
static bool basis_cache(CmsWorld2DOwner *w,VertexBasisCache *cache)
{
    *cache=(VertexBasisCache){0};
    if(w->source.schema!=CMS_WORLD2D_LEDGER_SCHEMA||w->source.point_count==0)return true;
    size_t reserved=3*w->source.object_count*sizeof(double)+w->source.boundary_count*sizeof(Bounds);
    size_t words=(w->source.point_count+63)/64;
    size_t required=reserved+words*sizeof(uint64_t)+w->source.point_count*sizeof(VertexBasis);
    if(required>9*w->storage.dof_count*sizeof(double))return true;
    cache->words=words;
    cache->ready=(uint64_t *)((unsigned char *)(w->vectors+w->storage.dof_count)+reserved);
    cache->basis=(VertexBasis *)(cache->ready+words);
    return true;
}

static CmsW2Vec sub(CmsW2Vec a,CmsW2Vec b){return (CmsW2Vec){a.x-b.x,a.y-b.y};}
static CmsW2Vec rot(CmsW2Vec a,double angle){double c=cos(angle),s=sin(angle);return (CmsW2Vec){c*a.x-s*a.y,s*a.x+c*a.y};}
static bool soft(const CmsWorld2DObject *o){return o->kind>CMS_WORLD2D_RIGID_BOX;}
static CmsW2Vec pos(const CmsWorld2DKinematics *s){return (CmsW2Vec){s->x,s->y};}
bool cms_world2d_contact_charge(CmsWorld2DOwner *w,uint64_t amount)
{
    if(amount>UINT64_MAX-w->attempted_work){w->attempted_work=UINT64_MAX;return false;}
    w->attempted_work+=amount;return w->attempted_work<=w->work_limit;
}
static CmsW2Segment segment(const CmsWorld2DOwner *w,size_t edge,size_t points[2])
{
    const CmsWorld2DBoundary *e=&w->boundaries[edge];(void)cms_world2d_point_index(w,e->a,&points[0]);(void)cms_world2d_point_index(w,e->b,&points[1]);
    return (CmsW2Segment){pos(&w->candidate[points[0]]),pos(&w->candidate[points[1]]),w->objects[cms_world2d_object_index(w,e->object)].radius};
}
static bool object_bounds(CmsWorld2DOwner *w,size_t o,Bounds *b)
{
    const CmsWorld2DObject *s=&w->objects[o];const CmsWorld2DKinematics *q=&w->candidate[w->source.point_count+o];
    if(!soft(s)) {
        double dx=s->radius,dy=dx;if(s->kind==CMS_WORLD2D_RIGID_BOX){dx=fabs(cos(q->angle))*s->half_width+fabs(sin(q->angle))*s->half_height;dy=fabs(sin(q->angle))*s->half_width+fabs(cos(q->angle))*s->half_height;}
        *b=(Bounds){q->x-dx,q->y-dy,q->x+dx,q->y+dy};return true;
    }
    *b=(Bounds){DBL_MAX,DBL_MAX,-DBL_MAX,-DBL_MAX};bool found=false;
    for(size_t i=0;i<w->source.point_count;i++)if(w->points[i].key.object==s->id){if(!cms_world2d_contact_charge(w,1))return false;const CmsWorld2DKinematics *p=&w->candidate[i];b->x0=fmin(b->x0,p->x-s->radius);b->y0=fmin(b->y0,p->y-s->radius);b->x1=fmax(b->x1,p->x+s->radius);b->y1=fmax(b->y1,p->y+s->radius);found=true;}
    return found;
}
static bool overlap(Bounds a,Bounds b){return a.x0<=b.x1+1e-8&&b.x0<=a.x1+1e-8&&a.y0<=b.y1+1e-8&&b.y0<=a.y1+1e-8;}
/* Conservative capsule AABB: excludes only pairs whose skin bounds are disjoint.
 * Same emission epsilon as the narrow phase. Schema4 retains original work path. */
static Bounds capsule_bounds(CmsW2Segment a)
{return (Bounds){fmin(a.a.x,a.b.x)-a.radius,fmin(a.a.y,a.b.y)-a.radius,fmax(a.a.x,a.b.x)+a.radius,fmax(a.a.y,a.b.y)+a.radius};}
static bool point_box(CmsW2Vec a,double radius,CmsW2Vec center,double angle,double hw,double hh,CmsW2Gap *g)
{
    CmsW2Vec p=rot(sub(a,center),-angle),b={fmax(-hw,fmin(hw,p.x)),fmax(-hh,fmin(hh,p.y))},d=sub(b,p);double l=hypot(d.x,d.y);
    if (l <= 1e-12)
      return false;
    CmsW2Vec n = rot((CmsW2Vec){d.x / l, d.y / l}, angle),
             world = rot(b, angle);
    *g=(CmsW2Gap){n,a,{center.x+world.x,center.y+world.y},l-radius,0,0};return isfinite(g->gap);
}
static bool add_dof(CmsWorld2DRow *row,uint32_t dof,double n,double tangent)
{
  if (dof > UINT16_MAX || row->count >= 12)
    return false;
  size_t i = row->count++;
  row->dof[i] = (uint16_t)dof;
  row->normal[i] = n;
  row->tangent[i] = tangent;
  return isfinite(n) && isfinite(tangent);
}
/* Schema5 shared cap: canonical incident-edge least-squares spin. The
 * precompiled degree-one/two neighborhood owns one velocity regardless of the
 * edge that discovered this vertex. Rigid spin and common-point torque are exact. */
static bool add_sorted(CmsWorld2DRow *r,uint32_t dof,double n,double t)
{
  if (dof > UINT16_MAX || !isfinite(n) || !isfinite(t))
    return false;
  size_t i = 0;
  while (i < r->count && r->dof[i] < dof)
    i++;
  if (i < r->count && r->dof[i] == dof) {
    r->normal[i] += n;
    r->tangent[i] += t;
    return isfinite(r->normal[i]) && isfinite(r->tangent[i]);
  }
    if(r->count>=12)return false;
    for(size_t k=r->count;k>i;k--){r->dof[k]=r->dof[k-1];r->normal[k]=r->normal[k-1];r->tangent[k]=r->tangent[k-1];}
    r->count++;r->dof[i]=(uint16_t)dof;r->normal[i]=n;r->tangent[i]=t;return true;
}
static bool vertex_side(CmsWorld2DOwner *w,CmsWorld2DRow *r,size_t vertex,CmsW2Vec c,CmsW2Vec normal,double sign,double lever,VertexBasisCache *cache)
{
    const CmsWorld2DBoundaryVertex *v=&w->boundary_vertex[vertex];double denominator=0;
    bool reusable=cache&&cache->basis&&v->count>1,hit=false;
    if(reusable){
        if(!cache->initialized){
            if(!cms_world2d_contact_charge(w,cache->words))return false;
            memset(cache->ready,0,cache->words*sizeof(*cache->ready));cache->initialized=true;
        }
        if(!cms_world2d_contact_charge(w,1))return false;
        hit=(cache->ready[vertex/64]&(UINT64_C(1)<<(vertex%64)))!=0;
    }
    if(!hit){
        if(!cms_world2d_contact_charge(w,2*v->count+1)||v->count==0)return false;
        for(unsigned k=0;k<v->count;k++){CmsW2Vec d=sub(pos(&w->candidate[v->neighbor[k]]),pos(&w->candidate[vertex]));denominator+=d.x*d.x+d.y*d.y;}
        if(denominator<=1e-24||!isfinite(denominator))return false;
    }
    CmsW2Vec tangent={-normal.y,normal.x};double mn,mt,gx=0,gy=0;
    if(w->source.schema>=CMS_WORLD2D_LEDGER_SCHEMA&&isfinite(lever)){
        /* At an exact radial cap the normal passes through the vertex, so
         * its spin moment is zero. The common tangent lever is radius+gap/2,
         * signed by side. Avoid subtracting rounded world response points.
         * Near-endpoint interior witnesses retain their nonradial moment. */
        mn=0;mt=lever;
    }else{
        CmsW2Vec offset=sub(c,pos(&w->candidate[vertex]));
        mn=offset.x*normal.y-offset.y*normal.x;mt=offset.x*tangent.y-offset.y*tangent.x;
    }
    for(unsigned k=0;k<v->count;k++) {
        double x,y;
        if(hit){x=cache->basis[vertex].x[k];y=cache->basis[vertex].y[k];}
        else{CmsW2Vec d=sub(pos(&w->candidate[v->neighbor[k]]),pos(&w->candidate[vertex]));x=-d.y/denominator;y=d.x/denominator;if(reusable){cache->basis[vertex].x[k]=x;cache->basis[vertex].y[k]=y;}}
        gx+=x;gy+=y;
        if(!add_sorted(r,(uint32_t)(3*v->neighbor[k]),sign*mn*x,sign*mt*x)||!add_sorted(r,(uint32_t)(3*v->neighbor[k]+1),sign*mn*y,sign*mt*y))return false;
    }
    if(reusable&&!hit){
        if(!cms_world2d_contact_charge(w,1))return false;
        cache->ready[vertex/64]|=UINT64_C(1)<<(vertex%64);
    }
    if(sign<0){r->feature_a=w->points[vertex].key.element;r->feature_kind_a=2;}else{r->feature_b=w->points[vertex].key.element;r->feature_kind_b=2;}
    return add_sorted(r,(uint32_t)(3*vertex),sign*(normal.x-mn*gx),sign*(tangent.x-mt*gx))&&add_sorted(r,(uint32_t)(3*vertex+1),sign*(normal.y-mn*gy),sign*(tangent.y-mt*gy));
}
static bool side(CmsWorld2DOwner *w,CmsWorld2DRow *row,size_t o,size_t edge,double weight,CmsW2Vec c,CmsW2Vec normal,double sign,double lever,VertexBasisCache *cache)
{
    CmsW2Vec tangent={-normal.y,normal.x};
    if(edge==SIZE_MAX) {
        size_t slot=w->source.point_count+o;CmsW2Vec d=sub(c,pos(&w->candidate[slot]));
        bool (*add)(CmsWorld2DRow *,uint32_t,double,double)=w->source.schema>=CMS_WORLD2D_SHARED_CAP_SCHEMA?add_sorted:add_dof;
        return add(row,(uint32_t)(3*slot),sign*normal.x,sign*tangent.x)&&add(row,(uint32_t)(3*slot+1),sign*normal.y,sign*tangent.y)&&add(row,(uint32_t)(3*slot+2),sign*(d.x*normal.y-d.y*normal.x),sign*(d.x*tangent.y-d.y*tangent.x));
    }
    size_t points[2];CmsW2Segment a=segment(w,edge,points);double j[4],jt[4];
    if(w->source.schema>=CMS_WORLD2D_SHARED_CAP_SCHEMA&&(weight<=1e-12||weight>=1-1e-12))return vertex_side(w,row,points[weight<=1e-12?0:1],c,normal,sign,(weight==0||weight==1)?lever:NAN,cache);
    if(!cms_w2_segment_jacobian(a,weight,c,normal,j)||!cms_w2_segment_jacobian(a,weight,c,tangent,jt))return false;
    for(size_t i=0;i<4;i++)if(!(w->source.schema>=CMS_WORLD2D_SHARED_CAP_SCHEMA?add_sorted:add_dof)(row,(uint32_t)(3*points[i/2]+i%2),sign*j[i],sign*jt[i]))return false;
    return true;
}
static CmsWorld2DResult emit(CmsWorld2DOwner *w,size_t a,size_t b,size_t ea,size_t eb,CmsW2Gap g,double ra,double rb,VertexBasisCache *cache)
{
    if(!isfinite(g.gap)||!isfinite(g.normal.x)||!isfinite(g.normal.y))return CMS_WORLD2D_NONFINITE;
    if(g.gap>1e-8)return CMS_WORLD2D_OK;
    CmsW2Vec c={(g.a.x+ra*g.normal.x+g.b.x-rb*g.normal.x)*.5,(g.a.y+ra*g.normal.y+g.b.y-rb*g.normal.y)*.5};
    CmsWorld2DRow row={.gap=g.gap,.object_a=w->objects[a].id,.object_b=w->objects[b].id,.feature_a=ea==SIZE_MAX?0:w->boundaries[ea].id,.feature_b=eb==SIZE_MAX?0:w->boundaries[eb].id,.feature_kind_a=ea==SIZE_MAX?0:1,.feature_kind_b=eb==SIZE_MAX?0:1,.friction=fmin(w->objects[a].friction,w->objects[b].friction)};
    if(!side(w,&row,a,ea,g.weight_a,c,g.normal,-1,ra+g.gap*.5,cache)||!side(w,&row,b,eb,g.weight_b,c,g.normal,1,-rb-g.gap*.5,cache))return w->attempted_work>w->work_limit?CMS_WORLD2D_WORK_LIMIT:CMS_WORLD2D_NONFINITE;
    /* Degenerate manifold duplicate (same generalized contact row) is removed.
     * Endpoint/corner ownership remains explicit in the row's DOFs/derivatives. */
    for(size_t i=w->candidate_contact_count;i>0;i--) {
        const CmsWorld2DRow *v=&w->contacts[i-1];if(v->object_a!=row.object_a||v->object_b!=row.object_b)break;
        if(!cms_world2d_contact_charge(w,1))return CMS_WORLD2D_WORK_LIMIT;
        if(v->feature_kind_a!=row.feature_kind_a||v->feature_kind_b!=row.feature_kind_b||v->feature_a!=row.feature_a||v->feature_b!=row.feature_b||v->count!=row.count)continue;
        bool same=true;for(size_t k=0;k<row.count;k++)if(v->dof[k]!=row.dof[k]||fabs(v->normal[k]-row.normal[k])>1e-10||fabs(v->tangent[k]-row.tangent[k])>1e-10)same=false;
        if(same)return CMS_WORLD2D_OK;
    }
    if(w->candidate_contact_count>=w->source.contact_capacity)return CMS_WORLD2D_CAPACITY;
    w->contacts[w->candidate_contact_count++]=row;return CMS_WORLD2D_OK;
}
static bool valid_capsule(CmsW2Segment s)
{
    double dx=s.b.x-s.a.x,dy=s.b.y-s.a.y,l2=dx*dx+dy*dy;
    return isfinite(s.a.x)&&isfinite(s.a.y)&&isfinite(s.b.x)&&isfinite(s.b.y)&&isfinite(l2)&&l2>1e-24;
}
static CmsWorld2DResult soft_pair(CmsWorld2DOwner *w,size_t a,size_t b,Bounds bounds_b,VertexBasisCache *cache)
{
    bool bs=soft(&w->objects[b]);
    /* Within this pair, a shared source7 vertex has one canonical box query
     * and endpoint row. A successful earlier query/emission may be reused;
     * full capsule validation/closest queries still precede this exclusion. */
    uint64_t box_endpoints[(CMS_WORLD2D_MAX_POINTS+63)/64];
    bool box_reuse=!bs&&w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA&&w->objects[b].kind==CMS_WORLD2D_RIGID_BOX;
    if(box_reuse){
        size_t words=(w->source.point_count+63)/64;
        if(!cms_world2d_contact_charge(w,words))return CMS_WORLD2D_WORK_LIMIT;
        memset(box_endpoints,0,words*sizeof(*box_endpoints));
    }
    /* Source7 reuses B capsule bounds only within this discovery call. The
     * force vector occupies the first DOF range. Reserve the next three
     * object ranges for velocity-ledger snapshots, including rediscovery.
     * Position ranges/exact projection may overwrite it after discovery.
     * If the existing scratch cannot hold every boundary, retain the old path.
     * No geometry, feature ordering, persistent state or allocation changes. */
    Bounds *bounds=NULL;
    if(bs&&w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA&&
       w->source.boundary_count*sizeof(Bounds)+3*w->source.object_count*sizeof(double)<=9*w->storage.dof_count*sizeof(double))
        bounds=(Bounds *)(w->vectors+w->storage.dof_count+3*w->source.object_count);
    /* Validate the second boundary once before sparse feature exclusion; invalid
     * capsules must not become hidden merely because an individual feature is far. */
    if(bs&&w->source.schema>=CMS_WORLD2D_SHARED_CAP_SCHEMA)
        for(size_t e=0;e<w->source.boundary_count;e++)if(w->boundaries[e].object==w->objects[b].id) {
            if(!cms_world2d_contact_charge(w,2))return CMS_WORLD2D_WORK_LIMIT;
            size_t points[2];CmsW2Segment sb=segment(w,e,points);
            if(!valid_capsule(sb))return CMS_WORLD2D_UNSUPPORTED;
            if(bounds){if(!cms_world2d_contact_charge(w,4))return CMS_WORLD2D_WORK_LIMIT;bounds[e]=capsule_bounds(sb);}
        }
    for(size_t ea=0;ea<w->source.boundary_count;ea++)if(w->boundaries[ea].object==w->objects[a].id) {
        size_t pa[2];CmsW2Segment sa=segment(w,ea,pa);Bounds bounds_a={0};
        if(w->source.schema>=CMS_WORLD2D_SHARED_CAP_SCHEMA) {
            if(!cms_world2d_contact_charge(w,6))return CMS_WORLD2D_WORK_LIMIT;
            if(!valid_capsule(sa))return CMS_WORLD2D_UNSUPPORTED;
            bounds_a=capsule_bounds(sa);
            if(!overlap(bounds_a,bounds_b))continue;
        }
        size_t end=bs?w->source.boundary_count:1;
        for(size_t eb=0;eb<end;eb++) {
            if(bs&&w->boundaries[eb].object!=w->objects[b].id)continue;
            CmsW2Gap g,endpoint_queries[4];size_t pb[2];CmsW2Segment sb={0};bool ok;
            if(bs&&w->source.schema>=CMS_WORLD2D_SHARED_CAP_SCHEMA) {
                if(bounds){
                    if(!cms_world2d_contact_charge(w,1))return CMS_WORLD2D_WORK_LIMIT;
                    if(!overlap(bounds_a,bounds[eb]))continue;
                    if(!cms_world2d_contact_charge(w,3))return CMS_WORLD2D_WORK_LIMIT;
                    sb=segment(w,eb,pb);
                }else{
                    if(!cms_world2d_contact_charge(w,4))return CMS_WORLD2D_WORK_LIMIT;
                    sb=segment(w,eb,pb);
                    if(!overlap(capsule_bounds(sa),capsule_bounds(sb)))continue;
                }
            }
            if(!cms_world2d_contact_charge(w,16))return CMS_WORLD2D_WORK_LIMIT;
            const CmsWorld2DObject *ob=&w->objects[b];const CmsWorld2DKinematics *qb=&w->candidate[w->source.point_count+b];
            if(w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA&&!cms_world2d_contact_charge(w,bs?20:ob->kind==CMS_WORLD2D_RIGID_DISC?8:0))return CMS_WORLD2D_WORK_LIMIT;
            if(bs){if(w->source.schema==CMS_WORLD2D_SCHEMA)sb=segment(w,eb,pb);ok=w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?cms_w2_segment_segment_line_manifold(sa,sb,&g,endpoint_queries):cms_w2_segment_segment(sa,sb,&g);}
            else if(ob->kind==CMS_WORLD2D_RIGID_DISC)ok=w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?cms_w2_segment_disc_line(sa,pos(qb),ob->radius,&g):cms_w2_segment_disc(sa,pos(qb),ob->radius,&g);
            else ok=cms_w2_segment_box(sa,pos(qb),qb->angle,ob->half_width,ob->half_height,&g);
            if(!ok)return CMS_WORLD2D_UNSUPPORTED;
            double rb=bs?sb.radius:ob->kind==CMS_WORLD2D_RIGID_DISC?ob->radius:0;
            CmsWorld2DResult result=emit(w,a,b,ea,bs?eb:SIZE_MAX,g,sa.radius,rb,cache);if(result!=CMS_WORLD2D_OK)return result;
            /* Endpoint manifold rows prevent parallel face contact from being
             * represented by an arbitrary one-sided closest witness. */
            for(size_t endpoint=0;endpoint<2;endpoint++) {
                size_t vertex=pa[endpoint];
                if(box_reuse){
                    if(!cms_world2d_contact_charge(w,1))return CMS_WORLD2D_WORK_LIMIT;
                    if(box_endpoints[vertex/64]&(UINT64_C(1)<<(vertex%64)))continue;
                }
                if(!cms_world2d_contact_charge(w,bs&&w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?4:8))return CMS_WORLD2D_WORK_LIMIT;
                CmsW2Vec p=endpoint==0?sa.a:sa.b;
                if(bs&&w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA){g=endpoint_queries[2+endpoint];ok=true;}
                else if(bs){ok=cms_w2_segment_disc(sb,p,sa.radius,&g);if(ok){CmsW2Vec v=g.a;g.a=g.b;g.b=v;g.normal.x=-g.normal.x;g.normal.y=-g.normal.y;g.weight_b=g.weight_a;g.weight_a=(double)endpoint;}}
                else if(ob->kind==CMS_WORLD2D_RIGID_BOX){ok=point_box(p,sa.radius,pos(qb),qb->angle,ob->half_width,ob->half_height,&g);g.weight_a=(double)endpoint;}
                else continue;
                if(!ok)return CMS_WORLD2D_UNSUPPORTED;
                result=emit(w,a,b,ea,bs?eb:SIZE_MAX,g,sa.radius,rb,cache);if(result!=CMS_WORLD2D_OK)return result;
                if(box_reuse){if(!cms_world2d_contact_charge(w,1))return CMS_WORLD2D_WORK_LIMIT;box_endpoints[vertex/64]|=UINT64_C(1)<<(vertex%64);}
            }
            /* Source7 owns both capsule endpoint sets. The closest witness
             * plus only A's endpoints misses the far endpoint of a shorter B
             * face, leaving its normal velocity unconstrained. Emit B's caps
             * through the same feature ownership, deduplication and row budget.
             * Earlier source versions retain their original trajectories. */
            if(bs&&w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA)for(size_t endpoint=0;endpoint<2;endpoint++) {
                if(!cms_world2d_contact_charge(w,bs&&w->source.schema==CMS_WORLD2D_LEDGER_SCHEMA?4:8))return CMS_WORLD2D_WORK_LIMIT;
                CmsW2Vec p=endpoint==0?sb.a:sb.b;
                if(!cms_world2d_contact_charge(w,8))return CMS_WORLD2D_WORK_LIMIT;
                if(!cms_w2_segment_disc_line(sa,p,sb.radius,&g))return CMS_WORLD2D_UNSUPPORTED;
                g.weight_b=(double)endpoint;
                result=emit(w,a,b,ea,eb,g,sa.radius,rb,cache);if(result!=CMS_WORLD2D_OK)return result;
            }
        }
    }
    return CMS_WORLD2D_OK;
}
static double dot(CmsW2Vec a,CmsW2Vec b){return a.x*b.x+a.y*b.y;}
static double span(const CmsWorld2DObject *o,const CmsWorld2DKinematics *q,CmsW2Vec n)
{
    return o->half_width*fabs(dot(rot((CmsW2Vec){1,0},q->angle),n))+o->half_height*fabs(dot(rot((CmsW2Vec){0,1},q->angle),n));
}
static CmsWorld2DResult boxes(CmsWorld2DOwner *w,size_t a,size_t b)
{
    const CmsWorld2DObject *oa=&w->objects[a],*ob=&w->objects[b];const CmsWorld2DKinematics *qa=&w->candidate[w->source.point_count+a],*qb=&w->candidate[w->source.point_count+b];
    if(!cms_world2d_contact_charge(w,32))return CMS_WORLD2D_WORK_LIMIT;
    CmsW2Vec axes[4]={rot((CmsW2Vec){1,0},qa->angle),rot((CmsW2Vec){0,1},qa->angle),rot((CmsW2Vec){1,0},qb->angle),rot((CmsW2Vec){0,1},qb->angle)},delta=sub(pos(qb),pos(qa)),normal={0};double gap=-INFINITY;
    for(size_t i=0;i<4;i++) {
        double d=dot(delta,axes[i]),g=fabs(d)-span(oa,qa,axes[i])-span(ob,qb,axes[i]);if(g>1e-8)return CMS_WORLD2D_OK;
        if(g>gap){gap=g;double sign=d>=0?1:-1;normal=(CmsW2Vec){sign*axes[i].x,sign*axes[i].y};}
    }
    double an=dot(pos(qa),normal)+span(oa,qa,normal),bn=dot(pos(qb),normal)-span(ob,qb,normal);CmsW2Vec tangent={-normal.y,normal.x};
    double alo=INFINITY,ahi=-INFINITY,blo=INFINITY,bhi=-INFINITY;
    for(size_t i=0;i<4;i++) {
        CmsW2Vec av=rot((CmsW2Vec){(i==0||i==3?-1:1)*oa->half_width,(i<2?-1:1)*oa->half_height},qa->angle),bv=rot((CmsW2Vec){(i==0||i==3?-1:1)*ob->half_width,(i<2?-1:1)*ob->half_height},qb->angle);
        av.x+=qa->x;av.y+=qa->y;bv.x+=qb->x;bv.y+=qb->y;
        if(fabs(dot(av,normal)-an)<1e-9){double x=dot(av,tangent);alo=fmin(alo,x);ahi=fmax(ahi,x);}
        if(fabs(dot(bv,normal)-bn)<1e-9){double x=dot(bv,tangent);blo=fmin(blo,x);bhi=fmax(bhi,x);}
    }
    double lo=fmax(alo,blo),hi=fmin(ahi,bhi);if(!isfinite(lo)||!isfinite(hi)||lo>hi+1e-9)return CMS_WORLD2D_UNSUPPORTED;
    size_t count=hi-lo>1e-9?2U:1U;
    for(size_t i=0;i<count;i++) {
        double x=i==0?lo:hi,n=.5*(an+bn);CmsW2Vec point={n*normal.x+x*tangent.x,n*normal.y+x*tangent.y};
        CmsW2Gap g={normal,point,point,gap,0,0};CmsWorld2DResult result=emit(w,a,b,SIZE_MAX,SIZE_MAX,g,0,0,NULL);if(result!=CMS_WORLD2D_OK)return result;
    }
    return CMS_WORLD2D_OK;
}
static CmsWorld2DResult rigid_pair(CmsWorld2DOwner *w,size_t a,size_t b)
{
    const CmsWorld2DObject *oa=&w->objects[a],*ob=&w->objects[b];const CmsWorld2DKinematics *qa=&w->candidate[w->source.point_count+a],*qb=&w->candidate[w->source.point_count+b];CmsW2Gap g;
    if(oa->kind==CMS_WORLD2D_RIGID_DISC&&ob->kind==CMS_WORLD2D_RIGID_DISC) {
        CmsW2Vec d=sub(pos(qb),pos(qa));double l=hypot(d.x,d.y);if(l<=1e-12)return CMS_WORLD2D_UNSUPPORTED;
        g=(CmsW2Gap){{d.x/l,d.y/l},pos(qa),pos(qb),l-oa->radius-ob->radius,0,0};return emit(w,a,b,SIZE_MAX,SIZE_MAX,g,oa->radius,ob->radius,NULL);
    }
    if(oa->kind==CMS_WORLD2D_RIGID_BOX&&ob->kind==CMS_WORLD2D_RIGID_BOX)return boxes(w,a,b);
    if(oa->kind==CMS_WORLD2D_RIGID_BOX)return rigid_pair(w,b,a);
    if(!point_box(pos(qa),oa->radius,pos(qb),qb->angle,ob->half_width,ob->half_height,&g))return CMS_WORLD2D_UNSUPPORTED;
    return emit(w,a,b,SIZE_MAX,SIZE_MAX,g,oa->radius,0,NULL);
}
CmsWorld2DResult cms_world2d_contact_discover(CmsWorld2DOwner *w)
{
    w->candidate_contact_count=0;if(!w->contact_enabled)return CMS_WORLD2D_OK;
    for(size_t i=0;i<w->source.object_count;i++)if(soft(&w->objects[i])) {
        bool matched=false,exterior=false;for(size_t j=0;j<w->source.object_count;j++)if(cms_world2d_collision_pair(w,w->objects[i].id,w->objects[j].id))matched=true;
        for(size_t j=0;j<w->source.boundary_count;j++)if(w->boundaries[j].object==w->objects[i].id)exterior=true;
        if(matched&&!exterior)return CMS_WORLD2D_UNSUPPORTED;
    }
    Bounds boxes[CMS_WORLD2D_MAX_OBJECTS];for(size_t i=0;i<w->source.object_count;i++)if(!object_bounds(w,i,&boxes[i]))return CMS_WORLD2D_WORK_LIMIT;
    VertexBasisCache cache;if(!basis_cache(w,&cache))return CMS_WORLD2D_WORK_LIMIT;
    for(size_t a=0;a<w->source.object_count;a++)for(size_t b=a+1;b<w->source.object_count;b++) {
        if(!cms_world2d_contact_charge(w,1))return CMS_WORLD2D_WORK_LIMIT;
        if(!cms_world2d_collision_pair(w,w->objects[a].id,w->objects[b].id)||(w->objects[a].fixed&&w->objects[b].fixed)||!overlap(boxes[a],boxes[b]))continue;
        if((soft(&w->objects[a])||soft(&w->objects[b]))&&w->source.boundary_count==0)return CMS_WORLD2D_UNSUPPORTED;
        CmsWorld2DResult result=soft(&w->objects[a])?soft_pair(w,a,b,boxes[b],&cache):soft(&w->objects[b])?soft_pair(w,b,a,boxes[a],&cache):rigid_pair(w,a,b);
        if(result!=CMS_WORLD2D_OK)return result;
    }
    return CMS_WORLD2D_OK;
}
