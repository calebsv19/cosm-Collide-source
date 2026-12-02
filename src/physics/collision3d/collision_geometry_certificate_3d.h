#ifndef BALL_COLLISION_GEOMETRY_CERTIFICATE_3D_H
#define BALL_COLLISION_GEOMETRY_CERTIFICATE_3D_H
#include "physics/collision3d/collision_source_geometry_oracle_3d.h"
typedef struct BallGeometryOracleSet3D {
    const BallSourceGeometryOracle3D *children;
    size_t count;
    BallCollisionAabb3D bounds;
} BallGeometryOracleSet3D;
typedef struct BallGeometryCertificateConfig3D {
    double tolerance_m;
    unsigned max_depth;
    size_t max_cells;
} BallGeometryCertificateConfig3D;
typedef enum BallGeometryCertificateStatus3D {
    BALL_GEOMETRY_CERTIFICATE_UNRESOLVED=0,
    BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND,
    BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE
} BallGeometryCertificateStatus3D;
typedef struct BallGeometryCertificate3D {
    BallGeometryCertificateStatus3D status;
    size_t cells, source_triangles;
    double certified_upper_m, witness_lower_m;
    BallCollisionVec3 witness_m;
} BallGeometryCertificate3D;
/* Certifies closed-solid directed distance within tolerance, conditional on
 * embedded oriented boundary inputs and the reported floating-point margin.
 * All source triangles are covered adaptively; volume coverage additionally
 * detects filled closed voids invisible on the proxy's outer surface.
 * Surface and volume traversal continue after depth-only uncertainty to seek a definite
 * witness. Uncertainty never becomes WITHIN_BOUND; budget/predicate failure
 * remains a stop, and every visited cell consumes the original finite budget. */
bool ball_geometry_certificate_3d_surface(const BallGeometryOracleSet3D *from,
    const BallGeometryOracleSet3D *to,const BallGeometryCertificateConfig3D *config,
    BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *out);
bool ball_geometry_certificate_3d_volume(const BallGeometryOracleSet3D *from,
    const BallGeometryOracleSet3D *to,const BallGeometryCertificateConfig3D *config,
    BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *out);
/* A straight swept sphere in negative space. WITHIN_BOUND means every point of
 * the segment has clearance greater than radius+margin. WITNESS_FAILURE means
 * a sampled point is definitely blocked. UNRESOLVED is never clearance. */
bool ball_geometry_certificate_3d_passage(const BallGeometryOracleSet3D *set,
    BallCollisionVec3 start,BallCollisionVec3 end,double radius_m,
    const BallGeometryCertificateConfig3D *config,BallSourceGeometryBudget3D *budget,
    BallGeometryCertificate3D *out);
#endif
