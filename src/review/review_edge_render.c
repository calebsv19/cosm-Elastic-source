#include "connected_mechanics_sim/review/review.h"
#include "kit_render.h"
#include <math.h>
static CoreResult line(KitRenderFrame *f,float ax,float ay,float bx,float by,KitRenderColor c,float w) {
    KitRenderLineCommand l={{ax,ay},{bx,by},w,c,kit_render_identity_transform()};return kit_render_push_line(f,&l);
}
static CoreResult render(KitRenderFrame *f,const CmsReviewSample *s,float cx,float base,float scale,KitRenderColor color,bool contact,bool centre) {
    const unsigned fixed[5][2]={{0,1},{1,3},{3,2},{2,0},{0,3}},symmetric[8][2]={{0,1},{1,3},{3,2},{2,0},{0,4},{1,4},{2,4},{3,4}};
    const unsigned (*edges)[2]=centre?symmetric:fixed;CoreResult result=core_result_ok();
    for(unsigned i=0;i<(centre?8u:5u)&&result.code==CORE_OK;i++) {
        unsigned a=edges[i][0],b=edges[i][1];
        result=line(f,cx+(float)s->cloth[a*2]*scale,base-(float)s->cloth[a*2+1]*scale,
            cx+(float)s->cloth[b*2]*scale,base-(float)s->cloth[b*2+1]*scale,color,i>=4?1:2);
    }
    for(unsigned i=0;i<(centre?5u:4u)&&result.code==CORE_OK;i++) {
        float x=cx+(float)s->cloth[2*i]*scale,y=base-(float)s->cloth[2*i+1]*scale;
        KitRenderColor c=i<2?(KitRenderColor){100,110,124,255}:color;
        result=line(f,x-4,y-4,x+4,y+4,c,2);
        if(result.code==CORE_OK)result=line(f,x-4,y+4,x+4,y-4,c,2);
    }
    KitRenderColor highlight=contact?(KitRenderColor){210,115,24,255}:(KitRenderColor){125,135,145,255};
    if(result.code==CORE_OK)result=line(f,cx+(float)s->cloth[4]*scale,base-(float)s->cloth[5]*scale,
        cx+(float)s->cloth[6]*scale,base-(float)s->cloth[7]*scale,highlight,3);
    for(unsigned i=0;i<2&&result.code==CORE_OK;i++) {
        double ix=s->endpoint_impulses[2*i],iy=s->endpoint_impulses[2*i+1],m=hypot(ix,iy);
        if(!contact||m<1e-12)continue;
        float x=cx+(float)s->cloth[4+2*i]*scale,y=base-(float)s->cloth[5+2*i]*scale;
        float dx=(float)(ix/m)*fminf((float)m*scale,scale*.25f),dy=-(float)(iy/m)*fminf((float)m*scale,scale*.25f);
        result=line(f,x,y,x+dx,y+dy,highlight,3);
        if(result.code==CORE_OK)result=line(f,x+dx,y+dy,x+dx*.75f-dy*.2f,y+dy*.75f+dx*.2f,highlight,2);
        if(result.code==CORE_OK)result=line(f,x+dx,y+dy,x+dx*.75f+dy*.2f,y+dy*.75f-dx*.2f,highlight,2);
    }
    return result;
}

CoreResult cms_review_edge_render(KitRenderFrame *f,const CmsReviewSample *s,float x,float y,float scale,KitRenderColor c,bool contact)
{return render(f,s,x,y,scale,c,contact,false);}
CoreResult cms_review_centre_render(KitRenderFrame *f,const CmsReviewSample *s,float x,float y,float scale,KitRenderColor c,bool contact)
{return render(f,s,x,y,scale,c,contact,true);}
