#include "connected_mechanics_sim/mechanics/mechanics_edge_response.h"
#include <math.h>
#include <string.h>
typedef CoreCollision2DVec2 V;
static V v(double x,double y){return core_collision2d_vec2(x,y);}
static V add(V a,V b){return v(a.x+b.x,a.y+b.y);}
static V sub(V a,V b){return v(a.x-b.x,a.y-b.y);}
static V mul(V a,double s){return v(a.x*s,a.y*s);}
static double dot(V a,V b){return a.x*b.x+a.y*b.y;}
static double cross(V a,V b){return a.x*b.y-a.y*b.x;}
static V perp(V a){return v(-a.y,a.x);}
/* A simultaneous sticking candidate for two contacts on the same material edge
 * and rigid body. Rejecting this candidate leaves the ordinary per-contact
 * Coulomb path available; acceptance requires both unilateral friction cones. */
bool connected_mechanics_sim_edge_stick_pair(const ConnectedMechanicsEdgeContactInput in[2],
    ConnectedMechanicsEdgeContactResponse out[2]){
    if(!in||!out)return false;
    for(unsigned k=0;k<2;++k){ConnectedMechanicsEdgeContactResponse check;
        if(!connected_mechanics_sim_edge_contact_response(&in[k],&check))return false;}
    for(unsigned i=0;i<2;++i)if(in[0].position[i].x!=in[1].position[i].x||in[0].position[i].y!=in[1].position[i].y||
        in[0].velocity[i].x!=in[1].velocity[i].x||in[0].velocity[i].y!=in[1].velocity[i].y||in[0].inverse_mass[i]!=in[1].inverse_mass[i])return false;
    if(in[0].body_position.x!=in[1].body_position.x||in[0].body_position.y!=in[1].body_position.y||
       in[0].body_velocity.x!=in[1].body_velocity.x||in[0].body_velocity.y!=in[1].body_velocity.y||
       in[0].body_omega!=in[1].body_omega||in[0].body_inverse_mass!=in[1].body_inverse_mass||in[0].body_inverse_inertia!=in[1].body_inverse_inertia)return false;
    double rows[4][7]={{0}},mass[7]={in[0].inverse_mass[0],in[0].inverse_mass[0],in[0].inverse_mass[1],in[0].inverse_mass[1],in[0].body_inverse_mass,in[0].body_inverse_mass,in[0].body_inverse_inertia};
    double velocity[7]={in[0].velocity[0].x,in[0].velocity[0].y,in[0].velocity[1].x,in[0].velocity[1].y,in[0].body_velocity.x,in[0].body_velocity.y,in[0].body_omega};
    V e=sub(in[0].position[1],in[0].position[0]);double length2=dot(e,e);
    for(unsigned k=0;k<2;++k){
        V offset=sub(in[k].point,add(mul(in[k].position[0],1-in[k].t),mul(in[k].position[1],in[k].t)));
        for(unsigned axis=0;axis<2;++axis){unsigned row=2*k+axis;V direction=axis?perp(in[k].normal):in[k].normal;
            V couple=mul(perp(e),cross(offset,direction)/length2);
            V a=sub(mul(direction,1-in[k].t),couple),b=add(mul(direction,in[k].t),couple);
            rows[row][0]=-a.x;rows[row][1]=-a.y;rows[row][2]=-b.x;rows[row][3]=-b.y;
            rows[row][4]=direction.x;rows[row][5]=direction.y;rows[row][6]=cross(sub(in[k].point,in[k].body_position),direction);
        }
    }
    double matrix[4][5]={{0}},scale=0;
    for(unsigned i=0;i<4;++i){for(unsigned j=0;j<4;++j){for(unsigned d=0;d<7;++d)matrix[i][j]+=rows[i][d]*mass[d]*rows[j][d];scale=fmax(scale,fabs(matrix[i][j]));}
        for(unsigned d=0;d<7;++d)matrix[i][4]-=rows[i][d]*velocity[d];}
    if(!isfinite(scale)||scale==0)return false;
    for(unsigned col=0;col<4;++col){unsigned pivot=col;for(unsigned row=col+1;row<4;++row)if(fabs(matrix[row][col])>fabs(matrix[pivot][col]))pivot=row;
        if(fabs(matrix[pivot][col])<1e-12*scale)return false;
        for(unsigned j=col;j<5;++j){double value=matrix[col][j];matrix[col][j]=matrix[pivot][j];matrix[pivot][j]=value;}
        double diagonal=matrix[col][col];for(unsigned j=col;j<5;++j)matrix[col][j]/=diagonal;
        for(unsigned row=0;row<4;++row)if(row!=col){double factor=matrix[row][col];for(unsigned j=col;j<5;++j)matrix[row][j]-=factor*matrix[col][j];}
    }
    ConnectedMechanicsEdgeContactResponse result[2];memset(result,0,sizeof(result));
    for(unsigned k=0;k<2;++k){double jn=matrix[2*k][4],jt=matrix[2*k+1][4];
        if(!isfinite(jn)||!isfinite(jt)||jn<0||fabs(jt)>in[k].friction*jn)return false;
        ConnectedMechanicsEdgeContactResponse *r=&result[k];r->normal_impulse=jn;r->tangent_impulse=jt;r->applied=jn>0;
        double impulse[7];for(unsigned d=0;d<7;++d){impulse[d]=rows[2*k][d]*jn+rows[2*k+1][d]*jt;if(!isfinite(impulse[d])||!isfinite(impulse[d]*mass[d]))return false;}
        for(unsigned i=0;i<2;++i){r->endpoint_impulse[i]=v(impulse[2*i],impulse[2*i+1]);r->endpoint_delta_velocity[i]=mul(r->endpoint_impulse[i],in[k].inverse_mass[i]);}
        r->impulse_on_edge=add(r->endpoint_impulse[0],r->endpoint_impulse[1]);
        r->body_delta_velocity=mul(v(impulse[4],impulse[5]),in[k].body_inverse_mass);r->body_angular_impulse=impulse[6];r->body_delta_omega=impulse[6]*in[k].body_inverse_inertia;
    }
    memcpy(out,result,sizeof(result));return true;
}
