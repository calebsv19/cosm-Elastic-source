#ifndef CMS_WORLD2D_CONTACT_GEOMETRY_H
#define CMS_WORLD2D_CONTACT_GEOMETRY_H
#include <stdbool.h>
/* Double precision capsule boundary queries. A normal points from A toward B;
 * gap is signed surface separation in meters. Witnesses are centerline points,
 * not response points. These queries neither mutate state nor imply CCD. */
typedef struct CmsW2Vec { double x,y; } CmsW2Vec;
typedef struct CmsW2Segment { CmsW2Vec a,b; double radius; } CmsW2Segment;
typedef struct CmsW2Gap {
    CmsW2Vec normal,a,b;
    double gap,weight_a,weight_b;
} CmsW2Gap;
bool cms_w2_segment_segment(CmsW2Segment,CmsW2Segment,CmsW2Gap *);
bool cms_w2_segment_disc(CmsW2Segment,CmsW2Vec,double,CmsW2Gap *);
bool cms_w2_segment_box(CmsW2Segment,CmsW2Vec,double,double,double,CmsW2Gap *);
/* At a common physical response point, weights alone lose the torque due to
 * thickness/friction. This segment Jacobian includes virtual segment rotation.
 * Output components are derivatives of response-point velocity along direction. */
bool cms_w2_segment_jacobian(CmsW2Segment,double,CmsW2Vec,CmsW2Vec,double [4]);
bool cms_w2_segment_disc_line(CmsW2Segment,CmsW2Vec,double,CmsW2Gap *);
bool cms_w2_segment_segment_line(CmsW2Segment,CmsW2Segment,CmsW2Gap *);
/* Same closest witness/tie order and rejection contract. The four witnesses
 * point A toward B: B endpoints first, then A endpoints. All are valid only
 * when the query succeeds; callers retain their original emission ordering. */
bool cms_w2_segment_segment_line_manifold(CmsW2Segment,CmsW2Segment,CmsW2Gap *,CmsW2Gap [4]);
#endif
