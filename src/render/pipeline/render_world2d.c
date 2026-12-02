#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include <math.h>
#include <stdio.h>
static size_t point_index(const CmsWorld2DView *v,CmsWorld2DKey key) {
    for(size_t i=0;i<v->point_count;i++)if(v->points[i].key.object==key.object&&v->points[i].key.element==key.element)return i;
    return SIZE_MAX;
}
static size_t object_index(const CmsWorld2DView *v,uint64_t id) {
    for(size_t i=0;i<v->object_count;i++)if(v->objects[i].id==id)return i;
    return SIZE_MAX;
}
static KitRenderColor object_color(size_t i) {
    static const KitRenderColor colors[]={{36,104,177,255},{196,113,38,255},{31,139,129,255},{144,91,174,255}};
    return colors[i%4];
}
static CoreResult world_line(KitRenderFrame *f,const ConnectedMechanicsFrameSnapshot *s,const CorePaneLeafRect *p,
    double ax,double ay,double bx,double by,KitRenderColor color,float width) {
    double x,y,z,u,v,d;
    if(!connected_mechanics_sim_viewport_project(&s->viewport.camera,(CoreViewport3DVec3d){ax,ay,0},p->rect.x+p->rect.width*.5,p->rect.y+p->rect.height*.52,&x,&y,&z)||
       !connected_mechanics_sim_viewport_project(&s->viewport.camera,(CoreViewport3DVec3d){bx,by,0},p->rect.x+p->rect.width*.5,p->rect.y+p->rect.height*.52,&u,&v,&d))
        return (CoreResult){CORE_ERR_INVALID_ARG,"world projection rejected"};
    KitRenderLineCommand c={{(float)x,(float)y},{(float)u,(float)v},width,color,kit_render_identity_transform()};
    return kit_render_push_line(f,&c);
}
static CoreResult point_line(KitRenderFrame *f,const ConnectedMechanicsFrameSnapshot *s,const CorePaneLeafRect *p,
    CmsWorld2DKey a,CmsWorld2DKey b,KitRenderColor color,float width) {
    const CmsWorld2DView *v=&s->world2d;size_t i=point_index(v,a),j=point_index(v,b);
    if(i==SIZE_MAX||j==SIZE_MAX)return (CoreResult){CORE_ERR_INVALID_ARG,"world geometry reference rejected"};
    return world_line(f,s,p,v->positions[i].x,v->positions[i].y,v->positions[j].x,v->positions[j].y,color,width);
}
CoreResult cms_world2d_render_geometry(KitRenderFrame *f,const ConnectedMechanicsFrameSnapshot *s,const CorePaneLeafRect *p) {
    const CmsWorld2DView *v=&s->world2d;CoreResult r=core_result_ok();
    if(!v->active)return r;
    for(int i=-5;i<=5&&r.code==CORE_OK;i++){
        double t=(double)i*.5;
        r=world_line(f,s,p,-2.5,t,2.5,t,(KitRenderColor){213,220,228,255},1);
        if(r.code==CORE_OK)r=world_line(f,s,p,t,-2.5,t,2.5,(KitRenderColor){213,220,228,255},1);
    }
    for(size_t i=0;i<v->constraint_count&&r.code==CORE_OK;i++){
        const CmsWorld2DConstraint *c=&v->constraints[i];KitRenderColor color=object_color(object_index(v,c->object));
        if(c->kind==CMS_WORLD2D_EDGE||c->kind==CMS_WORLD2D_TENSION)r=point_line(f,s,p,c->point[0],c->point[1],color,2);
        else if(c->kind==CMS_WORLD2D_BEND){
            r=point_line(f,s,p,c->point[0],c->point[1],color,1);
            if(r.code==CORE_OK)r=point_line(f,s,p,c->point[1],c->point[2],color,1);
        }else if(c->kind==CMS_WORLD2D_TRIANGLE||c->kind==CMS_WORLD2D_NEO_TRIANGLE){
            for(size_t e=0;e<3&&r.code==CORE_OK;e++)r=point_line(f,s,p,c->point[e],c->point[(e+1)%3],color,1);
        }else if(c->kind==CMS_WORLD2D_ATTACHMENT){
            size_t a=point_index(v,c->point[0]),b=object_index(v,c->rigid);
            if(a==SIZE_MAX||b==SIZE_MAX)return (CoreResult){CORE_ERR_INVALID_ARG,"world attachment geometry rejected"};
            const CmsWorld2DBodyState *body=&v->bodies[b];double co=cos(body->angle),si=sin(body->angle);
            r=world_line(f,s,p,v->positions[a].x,v->positions[a].y,body->x+co*c->target_x-si*c->target_y,body->y+si*c->target_x+co*c->target_y,(KitRenderColor){226,145,32,255},3);
        }
    }
    for(size_t i=0;i<v->boundary_count&&r.code==CORE_OK;i++)r=point_line(f,s,p,v->boundaries[i].a,v->boundaries[i].b,object_color(object_index(v,v->boundaries[i].object)),2.5f);
    for(size_t i=0;i<v->object_count&&r.code==CORE_OK;i++)if(v->objects[i].kind<=CMS_WORLD2D_RIGID_BOX){
        const CmsWorld2DObject *o=&v->objects[i];const CmsWorld2DBodyState *b=&v->bodies[i];
        KitRenderColor color=o->fixed?(KitRenderColor){104,112,126,255}:object_color(i);
        size_t n=o->kind==CMS_WORLD2D_RIGID_DISC?24u:4u;
        for(size_t e=0;e<n&&r.code==CORE_OK;e++){
            double x[2],y[2];
            for(size_t k=0;k<2;k++){
                size_t corner=(e+k)%n;double lx,ly;
                if(n==24){double angle=(double)corner*6.283185307179586/24;lx=o->radius*cos(angle);ly=o->radius*sin(angle);}
                else{lx=(corner==0||corner==3)?-o->half_width:o->half_width;ly=corner<2?-o->half_height:o->half_height;}
                x[k]=b->x+cos(b->angle)*lx-sin(b->angle)*ly;y[k]=b->y+sin(b->angle)*lx+cos(b->angle)*ly;
            }
            r=world_line(f,s,p,x[0],y[0],x[1],y[1],color,o->fixed?3:2.5f);
        }
        if(r.code==CORE_OK&&!o->fixed)r=world_line(f,s,p,b->x,b->y,b->x+cos(b->angle)*(o->kind==CMS_WORLD2D_RIGID_DISC?o->radius:o->half_width),b->y+sin(b->angle)*(o->kind==CMS_WORLD2D_RIGID_DISC?o->radius:o->half_width),color,1.5f);
    }
    for(size_t i=0;i<v->point_count&&r.code==CORE_OK;i++){
        double x,y,z;bool held=v->points[i].fixed;
        for(size_t j=0;j<v->constraint_count;j++)if(v->constraints[j].kind==CMS_WORLD2D_PIN&&point_index(v,v->constraints[j].point[0])==i)held=true;
        if(!connected_mechanics_sim_viewport_project(&s->viewport.camera,(CoreViewport3DVec3d){v->positions[i].x,v->positions[i].y,0},p->rect.x+p->rect.width*.5,p->rect.y+p->rect.height*.52,&x,&y,&z))return (CoreResult){CORE_ERR_INVALID_ARG,"world point projection rejected"};
        float size=held?9:5;KitRenderRectCommand c={{(float)x-size*.5f,(float)y-size*.5f,size,size},held?1:2,
            held?(KitRenderColor){225,145,32,255}:object_color(object_index(v,v->points[i].key.object)),kit_render_identity_transform()};
        r=kit_render_push_rect(f,&c);
    }
    return r;
}
CoreResult cms_world2d_render_inspector(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,KitRenderRect *rect,float bottom) {
    const CmsWorld2DView *v=&p->snapshot.world2d;char text[160];CoreResult r;
#define ROW(value) do { r=connected_mechanics_sim_render_inspector_row(p,f,rect,bottom,value);if(r.code!=CORE_OK)return r; } while(0)
    ROW(v->label);
    snprintf(text,sizeof(text),"Accepted tick %llu | %.3f s",(unsigned long long)v->accepted.accepted_tick,v->accepted.accepted_time);ROW(text);
    ROW(p->snapshot.run_state==CONNECTED_MECHANICS_RUN_FAULTED?"FAULT PAUSED - accepted state retained":p->snapshot.paused?"PAUSED":"PLAYING");
    if(p->snapshot.run_state==CONNECTED_MECHANICS_RUN_FAULTED)ROW(p->snapshot.session.fault);
    if(p->snapshot.agent_control[0])ROW(p->snapshot.agent_control);
    if(v->preset_id[0]){ROW(v->description);ROW(v->observation);}
    snprintf(text,sizeof(text),"%zu objects | %zu points",v->object_count,v->point_count);ROW(text);
    snprintf(text,sizeof(text),"%zu constraints | %zu boundaries",v->constraint_count,v->boundary_count);ROW(text);
    snprintf(text,sizeof(text),"Energy %.6g J",v->accepted.mechanical_j);ROW(text);
    snprintf(text,sizeof(text),"Contacts %llu | residual %.3g m",(unsigned long long)v->accepted.contact_count,v->accepted.exact_residual_m);ROW(text);
    snprintf(text,sizeof(text),"%u substeps | work %llu / %llu",v->controls.substeps,(unsigned long long)v->attempt.attempted_work,(unsigned long long)v->controls.work_limit);ROW(text);
    snprintf(text,sizeof(text),"Last solve %.2f ms | backlog %.3f s",(double)p->snapshot.session.timings[CMS_PROFILE_SOLVE].last_ns/1e6,p->snapshot.time_diagnostics.backlog_seconds);ROW(text);
    ROW("Space: Play/Pause | period: Step");ROW("R: Reset | F: Fit | drag: Pan");ROW("Wheel: Zoom | pause to change world");
    ROW("Planar models; discrete contacts.");ROW("No self-contact or 3D rigid coupling.");
    if(v->preset_id[0]){snprintf(text,sizeof(text),"Recipe: %s",v->preset_id);ROW(text);ROW(v->edit_hint);}
    ROW("MCP: author, validate, Apply or Revert.");
#undef ROW
    return core_result_ok();
}
