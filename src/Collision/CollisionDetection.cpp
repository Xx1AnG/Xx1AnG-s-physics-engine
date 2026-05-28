#include "mpe/Collision/CollisionDetection.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cmath>
#include <memory>
#include <vector>

#include "mpe/Core/Shape.h"

namespace mpe {

namespace {

float clampFloat(float value, float minValue, float maxValue) {
    return std::max(minValue, std::min(value, maxValue));
}

float component(const Vec3& value, int axis) {
    if (axis == 0) {
        return value.x;
    }

    if (axis == 1) {
        return value.y;
    }

    return value.z;
}

Vec3 withComponent(Vec3 value, int axis, float componentValue) {
    if (axis == 0) {
        value.x = componentValue;
    } else if (axis == 1) {
        value.y = componentValue;
    } else {
        value.z = componentValue;
    }

    return value;
}

float halfExtentComponent(const BoxShape& box, int axis) {
    return component(box.halfExtents, axis);
}

Vec3 boxLocalToWorld(const RigidBody& boxBody, const Vec3& localPoint) {
    return boxBody.getPosition() + boxBody.getOrientation().rotate(localPoint);
}

Vec3 worldToBoxLocal(const RigidBody& boxBody, const Vec3& worldPoint) {
    return boxBody.getOrientation().conjugated().rotate(worldPoint - boxBody.getPosition());
}

Vec3 boxAxisX(const RigidBody& boxBody) {
    return boxBody.getOrientation().rotate(Vec3(1.0f, 0.0f, 0.0f));
}

Vec3 boxAxisY(const RigidBody& boxBody) {
    return boxBody.getOrientation().rotate(Vec3(0.0f, 1.0f, 0.0f));
}

Vec3 boxAxisZ(const RigidBody& boxBody) {
    return boxBody.getOrientation().rotate(Vec3(0.0f, 0.0f, 1.0f));
}

float boxSupportRadiusAlongNormal(const RigidBody& boxBody, const BoxShape& box, const Vec3& normal) {
    return std::fabs(normal.dot(boxAxisX(boxBody))) * box.halfExtents.x +
           std::fabs(normal.dot(boxAxisY(boxBody))) * box.halfExtents.y +
           std::fabs(normal.dot(boxAxisZ(boxBody))) * box.halfExtents.z;
}

float supportExtentAgainstNormal(float axisDotNormal, float halfExtent) {
    if (axisDotNormal > 0.0001f) {
        return halfExtent;
    }

    if (axisDotNormal < -0.0001f) {
        return -halfExtent;
    }

    return 0.0f;
}

Vec3 boxSupportPointAgainstNormal(const RigidBody& boxBody, const BoxShape& box, const Vec3& normal) {
    const Vec3 axisX = boxAxisX(boxBody);
    const Vec3 axisY = boxAxisY(boxBody);
    const Vec3 axisZ = boxAxisZ(boxBody);

    return boxBody.getPosition() -
           axisX * supportExtentAgainstNormal(normal.dot(axisX), box.halfExtents.x) -
           axisY * supportExtentAgainstNormal(normal.dot(axisY), box.halfExtents.y) -
           axisZ * supportExtentAgainstNormal(normal.dot(axisZ), box.halfExtents.z);
}

Vec3 axisNormal(float delta, const Vec3& positiveAxis) {
    return delta >= 0.0f ? positiveAxis : -positiveAxis;
}

bool testObbAxis(const RigidBody& bodyA,
                 const BoxShape& boxA,
                 const RigidBody& bodyB,
                 const BoxShape& boxB,
                 const Vec3& axis,
                 float& minOverlap,
                 Vec3& minAxis) {
    if (axis.lengthSquared() <= 0.000001f) {
        return true;
    }

    const Vec3 normal = axis.normalized();
    const Vec3 delta = bodyA.getPosition() - bodyB.getPosition();
    const float radiusA = boxSupportRadiusAlongNormal(bodyA, boxA, normal);
    const float radiusB = boxSupportRadiusAlongNormal(bodyB, boxB, normal);
    const float centerDistance = std::fabs(delta.dot(normal));
    const float overlap = radiusA + radiusB - centerDistance;

    if (overlap <= 0.0f) {
        return false;
    }

    if (overlap < minOverlap) {
        minOverlap = overlap;
        minAxis = normal;
    }

    return true;
}

std::array<Vec3, 8> boxLocalCorners(const BoxShape& box) {
    const Vec3 half = box.halfExtents;
    return {
        Vec3(-half.x, -half.y, -half.z),
        Vec3(half.x, -half.y, -half.z),
        Vec3(half.x, half.y, -half.z),
        Vec3(-half.x, half.y, -half.z),
        Vec3(-half.x, -half.y, half.z),
        Vec3(half.x, -half.y, half.z),
        Vec3(half.x, half.y, half.z),
        Vec3(-half.x, half.y, half.z)
    };
}

int boxCornerId(const Vec3& localPoint) {
    const int xBit = localPoint.x >= 0.0f ? 1 : 0;
    const int yBit = localPoint.y >= 0.0f ? 1 : 0;
    const int zBit = localPoint.z >= 0.0f ? 1 : 0;
    return xBit + yBit * 2 + zBit * 4;
}

std::array<Vec3, 8> boxCornersWorld(const RigidBody& boxBody, const BoxShape& box) {
    const std::array<Vec3, 8> localCorners = boxLocalCorners(box);

    std::array<Vec3, 8> worldCorners{};
    for (std::size_t i = 0; i < localCorners.size(); ++i) {
        worldCorners[i] = boxLocalToWorld(boxBody, localCorners[i]);
    }

    return worldCorners;
}

bool pointInsideBox(const Vec3& point, const RigidBody& boxBody, const BoxShape& box) {
    constexpr float epsilon = 0.0001f;
    const Vec3 local = worldToBoxLocal(boxBody, point);
    return std::fabs(local.x) <= box.halfExtents.x + epsilon &&
           std::fabs(local.y) <= box.halfExtents.y + epsilon &&
           std::fabs(local.z) <= box.halfExtents.z + epsilon;
}

struct FaceInfo {
    int axis = 1;
    float sign = 1.0f;
    float alignment = 0.0f;
};

int boxFaceId(const FaceInfo& face) {
    return face.axis * 2 + (face.sign > 0.0f ? 1 : 0);
}

enum class BoxBoxAxisType {
    FaceA,
    FaceB,
    EdgeEdge
};

struct BoxBoxAxisInfo {
    BoxBoxAxisType type = BoxBoxAxisType::FaceA;
    int axisA = 0;
    int axisB = 0;
};

struct BoxBoxContactInfo {
    Contact contact;
    BoxBoxAxisInfo axis;
};

struct Segment {
    Vec3 start;
    Vec3 end;
};

struct BoxLocalEdge {
    Segment segment;
    int edgeAxis = 0;
    int edgeId = -1;
    int featureCode = -1;
    int startCorner = -1;
    int endCorner = -1;
};

struct SegmentClosestPoints {
    Vec3 pointA;
    Vec3 pointB;
    float parameterA = 0.0f;
    float parameterB = 0.0f;
};

struct SegmentPoint {
    Vec3 point;
    float parameter = 0.0f;
};

constexpr int kCapsuleStartFeature = 0;
constexpr int kCapsuleEndFeature = 1;
constexpr int kCapsuleSideFeature = 2;
constexpr int kCapsuleBoxRadiusClipFeature = 700;
constexpr int kCapsuleBoxOrdinalClipFeatureBase = 800;

int boxEdgeId(int edgeAxis, const Vec3& localPointOnEdge) {
    const int firstFixedAxis = edgeAxis == 0 ? 1 : 0;
    const int secondFixedAxis = edgeAxis == 2 ? 1 : 2;
    const int firstSign = component(localPointOnEdge, firstFixedAxis) >= 0.0f ? 1 : 0;
    const int secondSign = component(localPointOnEdge, secondFixedAxis) >= 0.0f ? 1 : 0;
    return edgeAxis * 4 + firstSign + secondSign * 2;
}

std::array<Vec3, 3> boxAxes(const RigidBody& boxBody) {
    return {
        boxAxisX(boxBody),
        boxAxisY(boxBody),
        boxAxisZ(boxBody)
    };
}

FaceInfo selectFace(const RigidBody& boxBody, const Vec3& desiredOutwardNormal) {
    const std::array<Vec3, 3> axes = boxAxes(boxBody);
    FaceInfo best;

    for (int i = 0; i < 3; ++i) {
        const float dotValue = desiredOutwardNormal.dot(axes[static_cast<std::size_t>(i)]);
        const float alignment = std::fabs(dotValue);
        if (alignment > best.alignment) {
            best.axis = i;
            best.sign = dotValue >= 0.0f ? 1.0f : -1.0f;
            best.alignment = alignment;
        }
    }

    return best;
}

Vec3 faceNormalWorld(const RigidBody& boxBody, const FaceInfo& face) {
    return boxAxes(boxBody)[static_cast<std::size_t>(face.axis)] * face.sign;
}

std::array<int, 2> tangentAxesForFace(int faceAxis) {
    if (faceAxis == 0) {
        return {1, 2};
    }

    if (faceAxis == 1) {
        return {0, 2};
    }

    return {0, 1};
}

constexpr int kBoxFaceFeatureBase = 100;
constexpr int kBoxVertexFeatureBase = 200;
constexpr int kBoxEdgeFeatureBase = 300;

int boxFaceFeatureCode(const FaceInfo& face) {
    return kBoxFaceFeatureBase + boxFaceId(face);
}

int boxVertexFeatureCode(int cornerId) {
    return kBoxVertexFeatureBase + cornerId;
}

int boxEdgeFeatureCode(int edgeId) {
    return kBoxEdgeFeatureBase + edgeId;
}

int boxFeatureOnReferenceFace(const Vec3& localPoint, const BoxShape& box, const FaceInfo& face) {
    constexpr float epsilon = 0.001f;
    const std::array<int, 2> tangents = tangentAxesForFace(face.axis);
    const float tangent0Limit = halfExtentComponent(box, tangents[0]);
    const float tangent1Limit = halfExtentComponent(box, tangents[1]);
    const bool onTangent0 =
        std::fabs(std::fabs(component(localPoint, tangents[0])) - tangent0Limit) <= epsilon;
    const bool onTangent1 =
        std::fabs(std::fabs(component(localPoint, tangents[1])) - tangent1Limit) <= epsilon;

    if (onTangent0 && onTangent1) {
        return boxVertexFeatureCode(boxCornerId(localPoint));
    }

    if (onTangent0 || onTangent1) {
        const int edgeAxis = onTangent0 ? tangents[1] : tangents[0];
        return boxEdgeFeatureCode(boxEdgeId(edgeAxis, localPoint));
    }

    return boxFaceFeatureCode(face);
}

int boxFeatureAtClosestPoint(const Vec3& localPoint, const BoxShape& box) {
    constexpr float epsilon = 0.001f;
    int boundaryAxes[3]{};
    int boundaryAxisCount = 0;

    for (int axis = 0; axis < 3; ++axis) {
        const float distanceToExtent =
            std::fabs(std::fabs(component(localPoint, axis)) - halfExtentComponent(box, axis));
        if (distanceToExtent <= epsilon) {
            boundaryAxes[boundaryAxisCount] = axis;
            ++boundaryAxisCount;
        }
    }

    if (boundaryAxisCount >= 3) {
        return boxVertexFeatureCode(boxCornerId(localPoint));
    }

    if (boundaryAxisCount == 2) {
        int edgeAxis = 0;
        for (int axis = 0; axis < 3; ++axis) {
            if (axis != boundaryAxes[0] && axis != boundaryAxes[1]) {
                edgeAxis = axis;
                break;
            }
        }

        return boxEdgeFeatureCode(boxEdgeId(edgeAxis, localPoint));
    }

    if (boundaryAxisCount == 1) {
        const int faceAxis = boundaryAxes[0];
        return boxFaceFeatureCode(FaceInfo{
            faceAxis,
            component(localPoint, faceAxis) >= 0.0f ? 1.0f : -1.0f,
            1.0f
        });
    }

    int nearestAxis = 0;
    float nearestDistance =
        halfExtentComponent(box, 0) - std::fabs(component(localPoint, 0));
    for (int axis = 1; axis < 3; ++axis) {
        const float distance =
            halfExtentComponent(box, axis) - std::fabs(component(localPoint, axis));
        if (distance < nearestDistance) {
            nearestAxis = axis;
            nearestDistance = distance;
        }
    }

    return boxFaceFeatureCode(FaceInfo{
        nearestAxis,
        component(localPoint, nearestAxis) >= 0.0f ? 1.0f : -1.0f,
        1.0f
    });
}

struct BoxEdgeFeature {
    int edgeId = -1;
    int cornerA = -1;
    int cornerB = -1;
};

BoxEdgeFeature boxEdgeFeatureFromCornerIds(int cornerA, int cornerB) {
    const int diff = cornerA ^ cornerB;
    if (cornerA < 0 || cornerB < 0 || !(diff == 1 || diff == 2 || diff == 4)) {
        return BoxEdgeFeature{};
    }

    const int edgeAxis = diff == 1 ? 0 : (diff == 2 ? 1 : 2);
    Vec3 localPointOnEdge;
    for (int axis = 0; axis < 3; ++axis) {
        if (axis == edgeAxis) {
            continue;
        }

        const int bit = axis == 0 ? 1 : (axis == 1 ? 2 : 4);
        localPointOnEdge = withComponent(
            localPointOnEdge,
            axis,
            (cornerA & bit) != 0 ? 1.0f : -1.0f);
    }

    return BoxEdgeFeature{
        boxEdgeId(edgeAxis, localPointOnEdge),
        cornerA,
        cornerB
    };
}

struct ClipVertex {
    Vec3 point;
    int featureCode = -1;
    int sourceCornerA = -1;
    int sourceCornerB = -1;
};

std::vector<int> sourceCorners(const ClipVertex& vertex) {
    std::vector<int> corners;
    if (vertex.sourceCornerA >= 0) {
        corners.push_back(vertex.sourceCornerA);
    }

    if (vertex.sourceCornerB >= 0 && vertex.sourceCornerB != vertex.sourceCornerA) {
        corners.push_back(vertex.sourceCornerB);
    }

    return corners;
}

bool featureMatchesSourceEdge(const ClipVertex& edgeVertex, const ClipVertex& otherVertex) {
    if (edgeVertex.sourceCornerA == edgeVertex.sourceCornerB ||
        edgeVertex.sourceCornerA < 0 ||
        edgeVertex.sourceCornerB < 0) {
        return false;
    }

    return otherVertex.sourceCornerA == edgeVertex.sourceCornerA ||
           otherVertex.sourceCornerA == edgeVertex.sourceCornerB ||
           otherVertex.sourceCornerB == edgeVertex.sourceCornerA ||
           otherVertex.sourceCornerB == edgeVertex.sourceCornerB;
}

BoxEdgeFeature incidentEdgeFromClipSegment(const ClipVertex& a, const ClipVertex& b) {
    if (featureMatchesSourceEdge(a, b)) {
        return boxEdgeFeatureFromCornerIds(a.sourceCornerA, a.sourceCornerB);
    }

    if (featureMatchesSourceEdge(b, a)) {
        return boxEdgeFeatureFromCornerIds(b.sourceCornerA, b.sourceCornerB);
    }

    const std::vector<int> cornersA = sourceCorners(a);
    const std::vector<int> cornersB = sourceCorners(b);
    for (int cornerA : cornersA) {
        for (int cornerB : cornersB) {
            const BoxEdgeFeature edge = boxEdgeFeatureFromCornerIds(cornerA, cornerB);
            if (edge.edgeId >= 0) {
                return edge;
            }
        }
    }

    return BoxEdgeFeature{};
}

ClipVertex interpolateClipVertex(const ClipVertex& a, const ClipVertex& b, float t) {
    const BoxEdgeFeature edge = incidentEdgeFromClipSegment(a, b);
    ClipVertex result;
    result.point = a.point + (b.point - a.point) * t;

    if (edge.edgeId >= 0) {
        result.featureCode = boxEdgeFeatureCode(edge.edgeId);
        result.sourceCornerA = edge.cornerA;
        result.sourceCornerB = edge.cornerB;
        return result;
    }

    result.featureCode = b.featureCode;
    result.sourceCornerA = b.sourceCornerA;
    result.sourceCornerB = b.sourceCornerB;
    return result;
}

std::vector<ClipVertex> faceVerticesInReferenceLocal(const RigidBody& incidentBody,
                                                     const BoxShape& incidentBox,
                                                     const FaceInfo& incidentFace,
                                                     const RigidBody& referenceBody) {
    const std::array<int, 2> tangents = tangentAxesForFace(incidentFace.axis);
    const float faceOffset = incidentFace.sign * halfExtentComponent(incidentBox, incidentFace.axis);
    const float tangent0 = halfExtentComponent(incidentBox, tangents[0]);
    const float tangent1 = halfExtentComponent(incidentBox, tangents[1]);

    std::vector<ClipVertex> vertices;
    vertices.reserve(4);

    const float signs[4][2] = {
        {-1.0f, -1.0f},
        {1.0f, -1.0f},
        {1.0f, 1.0f},
        {-1.0f, 1.0f}
    };

    for (const auto& tangentSign : signs) {
        Vec3 local;
        local = withComponent(local, incidentFace.axis, faceOffset);
        local = withComponent(local, tangents[0], tangentSign[0] * tangent0);
        local = withComponent(local, tangents[1], tangentSign[1] * tangent1);

        const int cornerId = boxCornerId(local);
        vertices.push_back(ClipVertex{
            worldToBoxLocal(referenceBody, boxLocalToWorld(incidentBody, local)),
            boxVertexFeatureCode(cornerId),
            cornerId,
            cornerId
        });
    }

    return vertices;
}

std::vector<ClipVertex> clipPolygonAgainstAxis(const std::vector<ClipVertex>& polygon,
                                               int axis,
                                               float limit,
                                               bool keepLessOrEqual) {
    std::vector<ClipVertex> clipped;
    if (polygon.empty()) {
        return clipped;
    }

    const auto distanceToPlane = [&](const ClipVertex& vertex) {
        return keepLessOrEqual
            ? limit - component(vertex.point, axis)
            : component(vertex.point, axis) - limit;
    };

    ClipVertex previous = polygon.back();
    float previousDistance = distanceToPlane(previous);
    bool previousInside = previousDistance >= -0.0001f;

    for (const ClipVertex& current : polygon) {
        const float currentDistance = distanceToPlane(current);
        const bool currentInside = currentDistance >= -0.0001f;

        if (currentInside != previousInside) {
            const float denominator = previousDistance - currentDistance;
            if (std::fabs(denominator) > 0.000001f) {
                const float t = previousDistance / denominator;
                clipped.push_back(interpolateClipVertex(previous, current, t));
            }
        }

        if (currentInside) {
            clipped.push_back(current);
        }

        previous = current;
        previousDistance = currentDistance;
        previousInside = currentInside;
    }

    return clipped;
}

Segment boxSupportEdgeAgainstNormal(const RigidBody& boxBody,
                                    const BoxShape& box,
                                    int edgeAxis,
                                    const Vec3& normal) {
    const std::array<Vec3, 3> axes = boxAxes(boxBody);
    Vec3 startLocal;
    Vec3 endLocal;

    for (int axis = 0; axis < 3; ++axis) {
        const float halfExtent = halfExtentComponent(box, axis);
        if (axis == edgeAxis) {
            startLocal = withComponent(startLocal, axis, -halfExtent);
            endLocal = withComponent(endLocal, axis, halfExtent);
            continue;
        }

        const float localCoordinate =
            -supportExtentAgainstNormal(normal.dot(axes[static_cast<std::size_t>(axis)]), halfExtent);
        startLocal = withComponent(startLocal, axis, localCoordinate);
        endLocal = withComponent(endLocal, axis, localCoordinate);
    }

    return Segment{
        boxLocalToWorld(boxBody, startLocal),
        boxLocalToWorld(boxBody, endLocal)
    };
}

int boxSupportEdgeIdAgainstNormal(const RigidBody& boxBody,
                                  const BoxShape& box,
                                  int edgeAxis,
                                  const Vec3& normal) {
    const std::array<Vec3, 3> axes = boxAxes(boxBody);
    Vec3 localPointOnEdge;

    for (int axis = 0; axis < 3; ++axis) {
        if (axis == edgeAxis) {
            continue;
        }

        const float halfExtent = halfExtentComponent(box, axis);
        const float localCoordinate =
            -supportExtentAgainstNormal(normal.dot(axes[static_cast<std::size_t>(axis)]), halfExtent);
        localPointOnEdge = withComponent(localPointOnEdge, axis, localCoordinate);
    }

    return boxEdgeId(edgeAxis, localPointOnEdge);
}

SegmentClosestPoints closestPointsBetweenSegmentsWithParameters(const Segment& segmentA,
                                                                const Segment& segmentB) {
    constexpr float epsilon = 0.000001f;
    const Vec3 directionA = segmentA.end - segmentA.start;
    const Vec3 directionB = segmentB.end - segmentB.start;
    const Vec3 offset = segmentA.start - segmentB.start;
    const float lengthA = directionA.dot(directionA);
    const float lengthB = directionB.dot(directionB);

    float parameterA = 0.0f;
    float parameterB = 0.0f;

    if (lengthA <= epsilon && lengthB <= epsilon) {
        return SegmentClosestPoints{segmentA.start, segmentB.start, 0.0f, 0.0f};
    }

    if (lengthA <= epsilon) {
        parameterB = clampFloat(directionB.dot(offset) / lengthB, 0.0f, 1.0f);
    } else {
        const float projectionA = directionA.dot(offset);

        if (lengthB <= epsilon) {
            parameterA = clampFloat(-projectionA / lengthA, 0.0f, 1.0f);
        } else {
            const float projectionB = directionB.dot(offset);
            const float axisDot = directionA.dot(directionB);
            const float denominator = lengthA * lengthB - axisDot * axisDot;

            if (std::fabs(denominator) > epsilon) {
                parameterA =
                    clampFloat((axisDot * projectionB - projectionA * lengthB) / denominator,
                               0.0f,
                               1.0f);
            } else {
                const float bStartOnA = (segmentB.start - segmentA.start).dot(directionA) / lengthA;
                const float bEndOnA = (segmentB.end - segmentA.start).dot(directionA) / lengthA;
                const float overlapMin = std::max(0.0f, std::min(bStartOnA, bEndOnA));
                const float overlapMax = std::min(1.0f, std::max(bStartOnA, bEndOnA));
                if (overlapMax >= overlapMin) {
                    parameterA = (overlapMin + overlapMax) * 0.5f;
                }
            }

            parameterB = (axisDot * parameterA + projectionB) / lengthB;

            if (parameterB < 0.0f) {
                parameterB = 0.0f;
                parameterA = clampFloat(-projectionA / lengthA, 0.0f, 1.0f);
            } else if (parameterB > 1.0f) {
                parameterB = 1.0f;
                parameterA = clampFloat((axisDot - projectionA) / lengthA, 0.0f, 1.0f);
            }
        }
    }

    return SegmentClosestPoints{
        segmentA.start + directionA * parameterA,
        segmentB.start + directionB * parameterB,
        parameterA,
        parameterB
    };
}

void closestPointsBetweenSegments(const Segment& segmentA,
                                  const Segment& segmentB,
                                  Vec3& outPointA,
                                  Vec3& outPointB) {
    const SegmentClosestPoints closest =
        closestPointsBetweenSegmentsWithParameters(segmentA, segmentB);
    outPointA = closest.pointA;
    outPointB = closest.pointB;
}

Segment capsuleSegment(const RigidBody& capsuleBody, const CapsuleShape& capsule) {
    const Vec3 axis = capsuleBody.getOrientation().rotate(Vec3(0.0f, 1.0f, 0.0f));
    return Segment{
        capsuleBody.getPosition() - axis * capsule.halfHeight,
        capsuleBody.getPosition() + axis * capsule.halfHeight
    };
}

SegmentPoint closestPointOnSegmentWithParameter(const Segment& segment, const Vec3& point) {
    const Vec3 direction = segment.end - segment.start;
    const float lengthSquared = direction.lengthSquared();
    if (lengthSquared <= 0.000001f) {
        return SegmentPoint{segment.start, 0.0f};
    }

    const float t = clampFloat((point - segment.start).dot(direction) / lengthSquared, 0.0f, 1.0f);
    return SegmentPoint{segment.start + direction * t, t};
}

Vec3 closestPointOnSegment(const Segment& segment, const Vec3& point) {
    return closestPointOnSegmentWithParameter(segment, point).point;
}

int capsuleFeatureAtParameter(float parameter) {
    if (parameter <= 0.001f) {
        return kCapsuleStartFeature;
    }

    if (parameter >= 0.999f) {
        return kCapsuleEndFeature;
    }

    return kCapsuleSideFeature;
}

ContactFeature capsulePlaneFeature(float capsuleParameter) {
    return ContactFeature{
        ContactFeatureType::CapsulePlane,
        capsuleFeatureAtParameter(capsuleParameter),
        0,
        -1,
        -1
    };
}

ContactFeature capsuleBoxFeature(float capsuleParameter, int boxFeature) {
    return ContactFeature{
        ContactFeatureType::CapsuleBox,
        capsuleFeatureAtParameter(capsuleParameter),
        boxFeature,
        -1,
        -1
    };
}

ContactFeature capsuleBoxSideClipFeature(int boxFeature,
                                         int capsuleBoundaryFeature,
                                         int clipBoundaryFeature,
                                         int ordinal) {
    if (capsuleBoundaryFeature == kCapsuleSideFeature && clipBoundaryFeature < 0) {
        clipBoundaryFeature = kCapsuleBoxOrdinalClipFeatureBase + ordinal;
    }

    return ContactFeature{
        ContactFeatureType::CapsuleBox,
        kCapsuleSideFeature,
        boxFeature,
        capsuleBoundaryFeature,
        clipBoundaryFeature
    };
}

ContactFeature capsuleCapsuleFeature(float parameterA, float parameterB) {
    return ContactFeature{
        ContactFeatureType::CapsuleCapsule,
        capsuleFeatureAtParameter(parameterA),
        capsuleFeatureAtParameter(parameterB),
        -1,
        -1
    };
}

struct SegmentAabbClosestPoints {
    Vec3 segmentPoint;
    Vec3 boxPoint;
    float distanceSquared = 0.0f;
    float segmentT = 0.0f;
};

Vec3 clampPointToAabb(const Vec3& point, const Vec3& halfExtents) {
    return Vec3(
        clampFloat(point.x, -halfExtents.x, halfExtents.x),
        clampFloat(point.y, -halfExtents.y, halfExtents.y),
        clampFloat(point.z, -halfExtents.z, halfExtents.z));
}

float distanceSquaredToLocalAabb(const Vec3& point, const Vec3& halfExtents, Vec3& outClosestPoint) {
    outClosestPoint = clampPointToAabb(point, halfExtents);
    return (point - outClosestPoint).lengthSquared();
}

void addSegmentAabbBreakpoint(std::vector<float>& breakpoints, float value) {
    if (value > 0.000001f && value < 0.999999f) {
        breakpoints.push_back(value);
    }
}

SegmentAabbClosestPoints closestPointsBetweenSegmentAndLocalAabb(const Segment& localSegment,
                                                                 const Vec3& halfExtents) {
    const Vec3 direction = localSegment.end - localSegment.start;
    std::vector<float> breakpoints;
    breakpoints.reserve(8);
    breakpoints.push_back(0.0f);
    breakpoints.push_back(1.0f);

    for (int axis = 0; axis < 3; ++axis) {
        const float axisDirection = component(direction, axis);
        if (std::fabs(axisDirection) <= 0.000001f) {
            continue;
        }

        const float start = component(localSegment.start, axis);
        const float limit = component(halfExtents, axis);
        addSegmentAabbBreakpoint(breakpoints, (-limit - start) / axisDirection);
        addSegmentAabbBreakpoint(breakpoints, (limit - start) / axisDirection);
    }

    std::sort(breakpoints.begin(), breakpoints.end());
    breakpoints.erase(
        std::unique(breakpoints.begin(),
                    breakpoints.end(),
                    [](float a, float b) {
                        return std::fabs(a - b) <= 0.000001f;
                    }),
        breakpoints.end());

    SegmentAabbClosestPoints best;
    best.distanceSquared = 3.402823466e+38f;

    const auto evaluate = [&](float t) {
        const Vec3 segmentPoint = localSegment.start + direction * t;
        Vec3 boxPoint;
        const float distanceSquared =
            distanceSquaredToLocalAabb(segmentPoint, halfExtents, boxPoint);
        const bool betterDistance = distanceSquared < best.distanceSquared - 0.000001f;
        const bool betterTie =
            std::fabs(distanceSquared - best.distanceSquared) <= 0.000001f &&
            std::fabs(t - 0.5f) < std::fabs(best.segmentT - 0.5f);
        if (betterDistance || betterTie) {
            best.segmentPoint = segmentPoint;
            best.boxPoint = boxPoint;
            best.distanceSquared = distanceSquared;
            best.segmentT = t;
        }
    };

    for (float breakpoint : breakpoints) {
        evaluate(breakpoint);
    }

    for (std::size_t i = 0; i + 1 < breakpoints.size(); ++i) {
        const float minT = breakpoints[i];
        const float maxT = breakpoints[i + 1];
        if (maxT - minT <= 0.000001f) {
            continue;
        }

        const float midT = (minT + maxT) * 0.5f;
        evaluate(midT);
        const Vec3 midPoint = localSegment.start + direction * midT;
        float numerator = 0.0f;
        float denominator = 0.0f;

        for (int axis = 0; axis < 3; ++axis) {
            const float value = component(midPoint, axis);
            const float axisDirection = component(direction, axis);
            const float limit = component(halfExtents, axis);
            float bound = 0.0f;
            bool active = false;

            if (value < -limit) {
                bound = -limit;
                active = true;
            } else if (value > limit) {
                bound = limit;
                active = true;
            }

            if (active) {
                numerator += axisDirection * (component(localSegment.start, axis) - bound);
                denominator += axisDirection * axisDirection;
            }
        }

        if (denominator > 0.000001f) {
            const float t = clampFloat(-numerator / denominator, minT, maxT);
            evaluate(t);
        }
    }

    return best;
}

void addUniqueContact(std::vector<Contact>& contacts, const Contact& contact) {
    constexpr float duplicateDistanceSquared = 0.0001f;
    for (const Contact& existing : contacts) {
        if ((existing.point - contact.point).lengthSquared() <= duplicateDistanceSquared) {
            return;
        }
    }

    contacts.push_back(contact);
}

void normalizeContactWeights(std::vector<Contact>& contacts, std::size_t firstContact) {
    const std::size_t count = contacts.size() - firstContact;
    if (count == 0) {
        return;
    }

    const float weight = 1.0f / static_cast<float>(count);
    for (std::size_t i = firstContact; i < contacts.size(); ++i) {
        contacts[i].weight = weight;
    }
}

bool sameContactFeature(const Contact& a, const Contact& b) {
    return a.feature.isValid() &&
           b.feature.isValid() &&
           a.feature.type == b.feature.type &&
           a.feature.featureA == b.feature.featureA &&
           a.feature.featureB == b.feature.featureB &&
           a.feature.featureC == b.feature.featureC &&
           a.feature.featureD == b.feature.featureD;
}

bool isDuplicateManifoldContact(const Contact& a, const Contact& b) {
    constexpr float duplicatePointDistanceSquared = 0.000025f;
    if (sameContactFeature(a, b)) {
        return true;
    }

    return (a.point - b.point).lengthSquared() <= duplicatePointDistanceSquared;
}

Vec3 averageContactNormal(const std::vector<Contact>& contacts) {
    Vec3 normal;
    for (const Contact& contact : contacts) {
        normal += contact.normal;
    }

    if (normal.lengthSquared() <= 0.000001f) {
        return Vec3(0.0f, 1.0f, 0.0f);
    }

    return normal.normalized();
}

float tangentDistanceSquared(const Contact& a, const Contact& b, const Vec3& normal) {
    const Vec3 delta = a.point - b.point;
    const Vec3 tangentDelta = delta - normal * delta.dot(normal);
    return tangentDelta.lengthSquared();
}

bool contactSelectionTieBreaksBefore(const Contact& candidate,
                                     const Contact& currentBest) {
    if (candidate.penetrationDepth > currentBest.penetrationDepth + 0.000001f) {
        return true;
    }

    if (candidate.penetrationDepth < currentBest.penetrationDepth - 0.000001f) {
        return false;
    }

    if (static_cast<int>(candidate.feature.type) != static_cast<int>(currentBest.feature.type)) {
        return static_cast<int>(candidate.feature.type) < static_cast<int>(currentBest.feature.type);
    }

    const int candidateFeatures[4] = {
        candidate.feature.featureA,
        candidate.feature.featureB,
        candidate.feature.featureC,
        candidate.feature.featureD
    };
    const int currentFeatures[4] = {
        currentBest.feature.featureA,
        currentBest.feature.featureB,
        currentBest.feature.featureC,
        currentBest.feature.featureD
    };

    for (int i = 0; i < 4; ++i) {
        if (candidateFeatures[i] != currentFeatures[i]) {
            return candidateFeatures[i] < currentFeatures[i];
        }
    }

    if (candidate.point.x != currentBest.point.x) {
        return candidate.point.x < currentBest.point.x;
    }

    if (candidate.point.y != currentBest.point.y) {
        return candidate.point.y < currentBest.point.y;
    }

    return candidate.point.z < currentBest.point.z;
}

std::vector<Contact> uniqueManifoldContacts(const std::vector<Contact>& contacts) {
    std::vector<Contact> uniqueContacts;
    uniqueContacts.reserve(contacts.size());

    for (const Contact& contact : contacts) {
        bool merged = false;
        for (Contact& existing : uniqueContacts) {
            if (!isDuplicateManifoldContact(contact, existing)) {
                continue;
            }

            if (contactSelectionTieBreaksBefore(contact, existing)) {
                existing = contact;
            }
            merged = true;
            break;
        }

        if (!merged) {
            uniqueContacts.push_back(contact);
        }
    }

    return uniqueContacts;
}

std::vector<Contact> reduceManifoldContacts(const std::vector<Contact>& contacts,
                                            std::size_t maxContacts) {
    std::vector<Contact> uniqueContacts = uniqueManifoldContacts(contacts);
    if (uniqueContacts.size() <= maxContacts) {
        return uniqueContacts;
    }

    const Vec3 normal = averageContactNormal(uniqueContacts);
    std::vector<Contact> selected;
    selected.reserve(maxContacts);
    std::vector<bool> used(uniqueContacts.size(), false);

    std::size_t deepestIndex = 0;
    for (std::size_t i = 1; i < uniqueContacts.size(); ++i) {
        if (contactSelectionTieBreaksBefore(uniqueContacts[i], uniqueContacts[deepestIndex])) {
            deepestIndex = i;
        }
    }

    selected.push_back(uniqueContacts[deepestIndex]);
    used[deepestIndex] = true;

    while (selected.size() < maxContacts) {
        std::size_t bestIndex = uniqueContacts.size();
        float bestDistance = -1.0f;

        for (std::size_t i = 0; i < uniqueContacts.size(); ++i) {
            if (used[i]) {
                continue;
            }

            float minDistance = 3.402823466e+38f;
            for (const Contact& selectedContact : selected) {
                minDistance =
                    std::min(minDistance,
                             tangentDistanceSquared(uniqueContacts[i], selectedContact, normal));
            }

            const bool betterDistance = minDistance > bestDistance + 0.000001f;
            const bool sameDistanceBetterContact =
                std::fabs(minDistance - bestDistance) <= 0.000001f &&
                (bestIndex == uniqueContacts.size() ||
                 contactSelectionTieBreaksBefore(uniqueContacts[i], uniqueContacts[bestIndex]));
            if (betterDistance || sameDistanceBetterContact) {
                bestDistance = minDistance;
                bestIndex = i;
            }
        }

        if (bestIndex == uniqueContacts.size()) {
            break;
        }

        selected.push_back(uniqueContacts[bestIndex]);
        used[bestIndex] = true;
    }

    return selected;
}

void reduceContactRange(std::vector<Contact>& contacts, std::size_t firstContact) {
    constexpr std::size_t maxContactsPerManifold = 4;
    if (contacts.size() <= firstContact) {
        return;
    }

    std::vector<Contact> manifoldContacts(
        contacts.begin() + static_cast<std::ptrdiff_t>(firstContact),
        contacts.end());
    std::vector<Contact> reducedContacts =
        reduceManifoldContacts(manifoldContacts, maxContactsPerManifold);

    contacts.erase(contacts.begin() + static_cast<std::ptrdiff_t>(firstContact), contacts.end());
    contacts.insert(contacts.end(), reducedContacts.begin(), reducedContacts.end());
    normalizeContactWeights(contacts, firstContact);
}

void appendBoxPlaneContacts(RigidBody& boxBody,
                            RigidBody& planeBody,
                            const Contact& referenceContact,
                            std::vector<Contact>& contacts) {
    const auto box = std::static_pointer_cast<BoxShape>(boxBody.getShape());
    const auto plane = std::static_pointer_cast<PlaneShape>(planeBody.getShape());
    const std::size_t firstContact = contacts.size();
    const std::array<Vec3, 8> localCorners = boxLocalCorners(*box);

    for (const Vec3& localCorner : localCorners) {
        const Vec3 corner = boxLocalToWorld(boxBody, localCorner);
        const float signedDistance = corner.dot(plane->normal) - plane->offset;
        if (signedDistance > 0.0001f) {
            continue;
        }

        Contact contact = referenceContact;
        contact.point = corner - plane->normal * signedDistance;
        contact.penetrationDepth = std::max(0.0f, -signedDistance);
        contact.feature = ContactFeature{
            ContactFeatureType::BoxPlaneCorner,
            boxCornerId(localCorner),
            0,
            -1,
            -1
        };
        addUniqueContact(contacts, contact);
    }

    if (contacts.size() == firstContact) {
        contacts.push_back(referenceContact);
    }

    normalizeContactWeights(contacts, firstContact);
}

void appendCapsulePlaneContacts(RigidBody& capsuleBody,
                                RigidBody& planeBody,
                                const Contact& referenceContact,
                                std::vector<Contact>& contacts) {
    const auto capsule = std::static_pointer_cast<CapsuleShape>(capsuleBody.getShape());
    const auto plane = std::static_pointer_cast<PlaneShape>(planeBody.getShape());
    const Segment segment = capsuleSegment(capsuleBody, *capsule);
    const Vec3 endpoints[2] = {segment.start, segment.end};
    const std::size_t firstContact = contacts.size();

    for (int i = 0; i < 2; ++i) {
        const float signedDistance = endpoints[i].dot(plane->normal) - plane->offset;
        if (signedDistance >= capsule->radius) {
            continue;
        }

        Contact contact = referenceContact;
        contact.point = endpoints[i] - plane->normal * signedDistance;
        contact.penetrationDepth = capsule->radius - signedDistance;
        contact.feature = capsulePlaneFeature(static_cast<float>(i));
        addUniqueContact(contacts, contact);
    }

    if (contacts.size() == firstContact) {
        contacts.push_back(referenceContact);
    }

    normalizeContactWeights(contacts, firstContact);
}

bool capsuleEndpointBoxContact(RigidBody& capsuleBody,
                               RigidBody& boxBody,
                               const CapsuleShape& capsule,
                               const BoxShape& box,
                               const Vec3& localEndpoint,
                               float endpointParameter,
                               Contact& outContact) {
    const Vec3 closestLocalPoint(
        clampFloat(localEndpoint.x, -box.halfExtents.x, box.halfExtents.x),
        clampFloat(localEndpoint.y, -box.halfExtents.y, box.halfExtents.y),
        clampFloat(localEndpoint.z, -box.halfExtents.z, box.halfExtents.z));
    const Vec3 delta = localEndpoint - closestLocalPoint;
    const float distanceSquared = delta.lengthSquared();

    Vec3 localNormal;
    Vec3 contactLocalPoint = closestLocalPoint;
    float penetrationDepth = 0.0f;

    if (distanceSquared > 0.000001f) {
        if (distanceSquared >= capsule.radius * capsule.radius) {
            return false;
        }

        const float distance = std::sqrt(distanceSquared);
        localNormal = delta / distance;
        penetrationDepth = capsule.radius - distance;
    } else {
        const float overlapX = box.halfExtents.x - std::fabs(localEndpoint.x);
        const float overlapY = box.halfExtents.y - std::fabs(localEndpoint.y);
        const float overlapZ = box.halfExtents.z - std::fabs(localEndpoint.z);

        localNormal = axisNormal(localEndpoint.x, Vec3(1.0f, 0.0f, 0.0f));
        float nearestFaceDistance = overlapX;
        contactLocalPoint = localEndpoint;
        contactLocalPoint.x = localNormal.x * box.halfExtents.x;

        if (overlapY < nearestFaceDistance) {
            localNormal = axisNormal(localEndpoint.y, Vec3(0.0f, 1.0f, 0.0f));
            nearestFaceDistance = overlapY;
            contactLocalPoint = localEndpoint;
            contactLocalPoint.y = localNormal.y * box.halfExtents.y;
        }

        if (overlapZ < nearestFaceDistance) {
            localNormal = axisNormal(localEndpoint.z, Vec3(0.0f, 0.0f, 1.0f));
            nearestFaceDistance = overlapZ;
            contactLocalPoint = localEndpoint;
            contactLocalPoint.z = localNormal.z * box.halfExtents.z;
        }

        penetrationDepth = capsule.radius + nearestFaceDistance;
    }

    outContact.bodyA = &capsuleBody;
    outContact.bodyB = &boxBody;
    outContact.point = boxLocalToWorld(boxBody, contactLocalPoint);
    outContact.normal = boxBody.getOrientation().rotate(localNormal).normalized();
    outContact.penetrationDepth = penetrationDepth;
    outContact.feature =
        capsuleBoxFeature(endpointParameter, boxFeatureAtClosestPoint(contactLocalPoint, box));
    return true;
}

struct CapsuleFaceClipFeature {
    int capsuleFeature = kCapsuleSideFeature;
    int clipBoundaryFeature = -1;
};

struct CapsuleFaceClipRange {
    float minT = 0.0f;
    float maxT = 1.0f;
    CapsuleFaceClipFeature minFeature{kCapsuleStartFeature, -1};
    CapsuleFaceClipFeature maxFeature{kCapsuleEndFeature, -1};
};

void setClipMin(CapsuleFaceClipRange& range,
                float t,
                const CapsuleFaceClipFeature& feature) {
    if (t > range.minT + 0.000001f) {
        range.minT = t;
        range.minFeature = feature;
    }
}

void setClipMax(CapsuleFaceClipRange& range,
                float t,
                const CapsuleFaceClipFeature& feature) {
    if (t < range.maxT - 0.000001f) {
        range.maxT = t;
        range.maxFeature = feature;
    }
}

bool clipLineRangeGreaterEqual(CapsuleFaceClipRange& range,
                               float startValue,
                               float directionValue,
                               float minValue,
                               const CapsuleFaceClipFeature& feature) {
    constexpr float epsilon = 0.000001f;
    if (std::fabs(directionValue) <= epsilon) {
        return startValue >= minValue - 0.0001f;
    }

    const float t = (minValue - startValue) / directionValue;
    if (directionValue > 0.0f) {
        setClipMin(range, t, feature);
    } else {
        setClipMax(range, t, feature);
    }

    return range.minT <= range.maxT + 0.000001f;
}

bool clipLineRangeLessEqual(CapsuleFaceClipRange& range,
                            float startValue,
                            float directionValue,
                            float maxValue,
                            const CapsuleFaceClipFeature& feature) {
    constexpr float epsilon = 0.000001f;
    if (std::fabs(directionValue) <= epsilon) {
        return startValue <= maxValue + 0.0001f;
    }

    const float t = (maxValue - startValue) / directionValue;
    if (directionValue > 0.0f) {
        setClipMax(range, t, feature);
    } else {
        setClipMin(range, t, feature);
    }

    return range.minT <= range.maxT + 0.000001f;
}

int boxFaceEdgeFeatureCode(const BoxShape& box,
                           const FaceInfo& face,
                           int boundaryAxis,
                           float boundarySign) {
    int edgeAxis = 0;
    for (int axis = 0; axis < 3; ++axis) {
        if (axis != face.axis && axis != boundaryAxis) {
            edgeAxis = axis;
            break;
        }
    }

    Vec3 localPointOnEdge;
    localPointOnEdge =
        withComponent(localPointOnEdge, face.axis, face.sign * halfExtentComponent(box, face.axis));
    localPointOnEdge =
        withComponent(localPointOnEdge, boundaryAxis, boundarySign * halfExtentComponent(box, boundaryAxis));

    return boxEdgeFeatureCode(boxEdgeId(edgeAxis, localPointOnEdge));
}

std::vector<BoxLocalEdge> boxLocalEdges(const BoxShape& box) {
    std::vector<BoxLocalEdge> edges;
    edges.reserve(12);

    const float signs[2] = {-1.0f, 1.0f};
    for (int edgeAxis = 0; edgeAxis < 3; ++edgeAxis) {
        const int firstFixedAxis = edgeAxis == 0 ? 1 : 0;
        const int secondFixedAxis = edgeAxis == 2 ? 1 : 2;

        for (float firstSign : signs) {
            for (float secondSign : signs) {
                Vec3 startLocal;
                Vec3 endLocal;
                startLocal =
                    withComponent(startLocal, edgeAxis, -halfExtentComponent(box, edgeAxis));
                endLocal =
                    withComponent(endLocal, edgeAxis, halfExtentComponent(box, edgeAxis));
                startLocal = withComponent(
                    startLocal,
                    firstFixedAxis,
                    firstSign * halfExtentComponent(box, firstFixedAxis));
                endLocal = withComponent(
                    endLocal,
                    firstFixedAxis,
                    firstSign * halfExtentComponent(box, firstFixedAxis));
                startLocal = withComponent(
                    startLocal,
                    secondFixedAxis,
                    secondSign * halfExtentComponent(box, secondFixedAxis));
                endLocal = withComponent(
                    endLocal,
                    secondFixedAxis,
                    secondSign * halfExtentComponent(box, secondFixedAxis));

                const int edgeId = boxEdgeId(edgeAxis, startLocal);
                edges.push_back(BoxLocalEdge{
                    Segment{startLocal, endLocal},
                    edgeAxis,
                    edgeId,
                    boxEdgeFeatureCode(edgeId),
                    boxCornerId(startLocal),
                    boxCornerId(endLocal)
                });
            }
        }
    }

    return edges;
}

struct CapsuleBoxEdgeCandidate {
    BoxLocalEdge edge;
    SegmentClosestPoints closest;
    float distanceSquared = 3.402823466e+38f;
    float axisAlignment = 0.0f;
};

CapsuleBoxEdgeCandidate bestCapsuleBoxEdgeCandidate(const Segment& localSegment,
                                                    const BoxShape& box) {
    const Vec3 capsuleDirection = localSegment.end - localSegment.start;
    const float capsuleLengthSquared = capsuleDirection.lengthSquared();
    CapsuleBoxEdgeCandidate best;

    for (const BoxLocalEdge& edge : boxLocalEdges(box)) {
        const SegmentClosestPoints closest =
            closestPointsBetweenSegmentsWithParameters(localSegment, edge.segment);
        const float distanceSquared = (closest.pointA - closest.pointB).lengthSquared();
        const Vec3 edgeDirection = edge.segment.end - edge.segment.start;
        const float edgeLengthSquared = edgeDirection.lengthSquared();
        float alignment = 0.0f;
        if (capsuleLengthSquared > 0.000001f && edgeLengthSquared > 0.000001f) {
            alignment = std::fabs(capsuleDirection.dot(edgeDirection)) /
                        std::sqrt(capsuleLengthSquared * edgeLengthSquared);
        }

        const bool closer = distanceSquared < best.distanceSquared - 0.000001f;
        const bool sameDistanceBetterAlignment =
            std::fabs(distanceSquared - best.distanceSquared) <= 0.000001f &&
            alignment > best.axisAlignment;
        if (closer || sameDistanceBetterAlignment) {
            best.edge = edge;
            best.closest = closest;
            best.distanceSquared = distanceSquared;
            best.axisAlignment = alignment;
        }
    }

    return best;
}

int boxEdgeBoundaryFeature(const BoxLocalEdge& edge, float edgeParameter, int ordinal) {
    if (edgeParameter <= 0.001f) {
        return boxVertexFeatureCode(edge.startCorner);
    }

    if (edgeParameter >= 0.999f) {
        return boxVertexFeatureCode(edge.endCorner);
    }

    return kCapsuleBoxOrdinalClipFeatureBase + ordinal;
}

ContactFeature capsuleBoxSideEdgeFeature(const BoxLocalEdge& edge,
                                         float capsuleParameter,
                                         float edgeParameter,
                                         int ordinal) {
    int capsuleBoundaryFeature = capsuleFeatureAtParameter(capsuleParameter);
    if (capsuleBoundaryFeature == kCapsuleSideFeature) {
        capsuleBoundaryFeature = kCapsuleBoxOrdinalClipFeatureBase + ordinal;
    }

    return ContactFeature{
        ContactFeatureType::CapsuleBox,
        kCapsuleSideFeature,
        edge.featureCode,
        capsuleBoundaryFeature,
        boxEdgeBoundaryFeature(edge, edgeParameter, ordinal)
    };
}

bool appendCapsuleBoxSideFaceContacts(RigidBody& capsuleBody,
                                      RigidBody& boxBody,
                                      const CapsuleShape& capsule,
                                      const BoxShape& box,
                                      const Contact& referenceContact,
                                      std::vector<Contact>& contacts) {
    if (referenceContact.feature.featureA != kCapsuleSideFeature) {
        return false;
    }

    const FaceInfo referenceFace = selectFace(boxBody, referenceContact.normal);
    if (referenceFace.alignment < 0.85f) {
        return false;
    }

    const Segment worldSegment = capsuleSegment(capsuleBody, capsule);
    const Segment localSegment{
        worldToBoxLocal(boxBody, worldSegment.start),
        worldToBoxLocal(boxBody, worldSegment.end)
    };
    const Vec3 localDirection = localSegment.end - localSegment.start;
    const float lengthSquared = localDirection.lengthSquared();
    if (lengthSquared <= 0.000001f) {
        return false;
    }

    const Vec3 localAxis = localDirection / std::sqrt(lengthSquared);
    if (std::fabs(component(localAxis, referenceFace.axis)) > 0.45f) {
        return false;
    }

    CapsuleFaceClipRange range;
    const std::array<int, 2> tangents = tangentAxesForFace(referenceFace.axis);

    for (int tangentAxis : tangents) {
        const float limit = halfExtentComponent(box, tangentAxis);
        const float startValue = component(localSegment.start, tangentAxis);
        const float directionValue = component(localDirection, tangentAxis);

        const CapsuleFaceClipFeature lowerFeature{
            kCapsuleSideFeature,
            boxFaceEdgeFeatureCode(box, referenceFace, tangentAxis, -1.0f)
        };
        const CapsuleFaceClipFeature upperFeature{
            kCapsuleSideFeature,
            boxFaceEdgeFeatureCode(box, referenceFace, tangentAxis, 1.0f)
        };

        if (!clipLineRangeGreaterEqual(range, startValue, directionValue, -limit, lowerFeature) ||
            !clipLineRangeLessEqual(range, startValue, directionValue, limit, upperFeature)) {
            return false;
        }
    }

    const float faceExtent = halfExtentComponent(box, referenceFace.axis);
    const float startSignedDistance =
        component(localSegment.start, referenceFace.axis) * referenceFace.sign - faceExtent;
    const float directionSignedDistance =
        component(localDirection, referenceFace.axis) * referenceFace.sign;
    const CapsuleFaceClipFeature radiusClipFeature{
        kCapsuleSideFeature,
        kCapsuleBoxRadiusClipFeature
    };
    if (!clipLineRangeLessEqual(
            range,
            startSignedDistance,
            directionSignedDistance,
            capsule.radius,
            radiusClipFeature)) {
        return false;
    }

    range.minT = clampFloat(range.minT, 0.0f, 1.0f);
    range.maxT = clampFloat(range.maxT, 0.0f, 1.0f);
    if (range.maxT < range.minT - 0.000001f) {
        return false;
    }

    const std::size_t firstContact = contacts.size();
    const float parameters[2] = {range.minT, range.maxT};
    const CapsuleFaceClipFeature features[2] = {range.minFeature, range.maxFeature};
    const Vec3 localNormal = withComponent(Vec3(), referenceFace.axis, referenceFace.sign);
    const Vec3 worldNormal = boxBody.getOrientation().rotate(localNormal).normalized();

    for (int i = 0; i < 2; ++i) {
        if (i == 1 && std::fabs(parameters[1] - parameters[0]) <= 0.001f) {
            continue;
        }

        const Vec3 localCenter = localSegment.start + localDirection * parameters[i];
        const float signedDistance =
            component(localCenter, referenceFace.axis) * referenceFace.sign - faceExtent;
        if (signedDistance >= capsule.radius + 0.0001f) {
            continue;
        }

        Vec3 contactLocalPoint = localCenter - localNormal * signedDistance;
        contactLocalPoint =
            withComponent(contactLocalPoint, referenceFace.axis, referenceFace.sign * faceExtent);

        Contact contact = referenceContact;
        contact.point = boxLocalToWorld(boxBody, contactLocalPoint);
        contact.normal = worldNormal;
        contact.penetrationDepth = std::max(0.0f, capsule.radius - signedDistance);
        contact.feature = capsuleBoxSideClipFeature(
            boxFeatureOnReferenceFace(contactLocalPoint, box, referenceFace),
            features[i].capsuleFeature,
            features[i].clipBoundaryFeature,
            i);
        addUniqueContact(contacts, contact);
    }

    return contacts.size() > firstContact;
}

bool appendCapsuleBoxSideEdgeContacts(RigidBody& capsuleBody,
                                      RigidBody& boxBody,
                                      const CapsuleShape& capsule,
                                      const BoxShape& box,
                                      const Contact& referenceContact,
                                      const Segment& localSegment,
                                      std::vector<Contact>& contacts) {
    if (referenceContact.feature.featureA != kCapsuleSideFeature) {
        return false;
    }

    const Vec3 capsuleDirection = localSegment.end - localSegment.start;
    const float capsuleLengthSquared = capsuleDirection.lengthSquared();
    if (capsuleLengthSquared <= 0.000001f) {
        return false;
    }

    const CapsuleBoxEdgeCandidate candidate = bestCapsuleBoxEdgeCandidate(localSegment, box);
    if (candidate.axisAlignment < 0.94f ||
        candidate.distanceSquared >= capsule.radius * capsule.radius + 0.000001f) {
        return false;
    }

    const Vec3 edgeDirection = candidate.edge.segment.end - candidate.edge.segment.start;
    const float edgeLengthSquared = edgeDirection.lengthSquared();
    if (edgeLengthSquared <= 0.000001f) {
        return false;
    }

    const float edgeStartOnCapsule =
        (candidate.edge.segment.start - localSegment.start).dot(capsuleDirection) /
        capsuleLengthSquared;
    const float edgeEndOnCapsule =
        (candidate.edge.segment.end - localSegment.start).dot(capsuleDirection) /
        capsuleLengthSquared;
    float minT = std::max(0.0f, std::min(edgeStartOnCapsule, edgeEndOnCapsule));
    float maxT = std::min(1.0f, std::max(edgeStartOnCapsule, edgeEndOnCapsule));
    minT = clampFloat(minT, 0.0f, 1.0f);
    maxT = clampFloat(maxT, 0.0f, 1.0f);

    if (maxT - minT <= 0.001f) {
        return false;
    }

    const std::size_t firstContact = contacts.size();
    const float parameters[2] = {minT, maxT};
    const Vec3 localFallbackNormal =
        boxBody.getOrientation().conjugated().rotate(referenceContact.normal).normalized();

    for (int i = 0; i < 2; ++i) {
        const float capsuleParameter = parameters[i];
        const Vec3 capsulePoint = localSegment.start + capsuleDirection * capsuleParameter;
        const SegmentPoint edgePoint =
            closestPointOnSegmentWithParameter(candidate.edge.segment, capsulePoint);
        const Vec3 delta = capsulePoint - edgePoint.point;
        const float distanceSquared = delta.lengthSquared();
        if (distanceSquared >= capsule.radius * capsule.radius + 0.000001f) {
            continue;
        }

        const float distance = std::sqrt(distanceSquared);
        const Vec3 localNormal =
            distance > 0.0001f ? delta / distance : localFallbackNormal;

        Contact contact = referenceContact;
        contact.point = boxLocalToWorld(boxBody, edgePoint.point);
        contact.normal = boxBody.getOrientation().rotate(localNormal).normalized();
        contact.penetrationDepth = std::max(0.0f, capsule.radius - distance);
        contact.feature = capsuleBoxSideEdgeFeature(
            candidate.edge,
            capsuleParameter,
            edgePoint.parameter,
            i);
        addUniqueContact(contacts, contact);
    }

    return contacts.size() > firstContact;
}

void appendCapsuleBoxContacts(RigidBody& capsuleBody,
                              RigidBody& boxBody,
                              const Contact& referenceContact,
                              std::vector<Contact>& contacts) {
    const auto capsule = std::static_pointer_cast<CapsuleShape>(capsuleBody.getShape());
    const auto box = std::static_pointer_cast<BoxShape>(boxBody.getShape());
    const Segment worldSegment = capsuleSegment(capsuleBody, *capsule);
    const Segment localSegment{
        worldToBoxLocal(boxBody, worldSegment.start),
        worldToBoxLocal(boxBody, worldSegment.end)
    };
    const Vec3 localEndpoints[2] = {localSegment.start, localSegment.end};
    const std::size_t firstContact = contacts.size();

    appendCapsuleBoxSideFaceContacts(
        capsuleBody,
        boxBody,
        *capsule,
        *box,
        referenceContact,
        contacts);

    if (contacts.size() < firstContact + 2) {
        appendCapsuleBoxSideEdgeContacts(
            capsuleBody,
            boxBody,
            *capsule,
            *box,
            referenceContact,
            localSegment,
            contacts);
    }

    if (contacts.size() < firstContact + 2) {
        for (int i = 0; i < 2; ++i) {
            Contact contact;
            if (capsuleEndpointBoxContact(
                    capsuleBody,
                    boxBody,
                    *capsule,
                    *box,
                    localEndpoints[i],
                    static_cast<float>(i),
                    contact)) {
                addUniqueContact(contacts, contact);
            }
        }
    }

    if (contacts.size() == firstContact) {
        contacts.push_back(referenceContact);
    } else if (contacts.size() == firstContact + 1 &&
               referenceContact.feature.featureA == kCapsuleSideFeature) {
        addUniqueContact(contacts, referenceContact);
    }

    normalizeContactWeights(contacts, firstContact);
}

void appendCapsuleCapsuleContacts(RigidBody& bodyA,
                                  RigidBody& bodyB,
                                  const Contact& referenceContact,
                                  std::vector<Contact>& contacts) {
    const auto capsuleA = std::static_pointer_cast<CapsuleShape>(bodyA.getShape());
    const auto capsuleB = std::static_pointer_cast<CapsuleShape>(bodyB.getShape());
    const Segment segmentA = capsuleSegment(bodyA, *capsuleA);
    const Segment segmentB = capsuleSegment(bodyB, *capsuleB);
    const Vec3 directionA = segmentA.end - segmentA.start;
    const Vec3 directionB = segmentB.end - segmentB.start;
    const float lengthSquaredA = directionA.lengthSquared();
    const float lengthSquaredB = directionB.lengthSquared();
    const std::size_t firstContact = contacts.size();

    if (lengthSquaredA > 0.000001f && lengthSquaredB > 0.000001f) {
        const Vec3 axisA = directionA / std::sqrt(lengthSquaredA);
        const Vec3 axisB = directionB / std::sqrt(lengthSquaredB);
        if (std::fabs(axisA.dot(axisB)) > 0.98f) {
            const float bStartOnA = (segmentB.start - segmentA.start).dot(directionA) / lengthSquaredA;
            const float bEndOnA = (segmentB.end - segmentA.start).dot(directionA) / lengthSquaredA;
            const float overlapMin = std::max(0.0f, std::min(bStartOnA, bEndOnA));
            const float overlapMax = std::min(1.0f, std::max(bStartOnA, bEndOnA));

            if (overlapMax >= overlapMin) {
                const float parameters[2] = {overlapMin, overlapMax};
                for (int i = 0; i < 2; ++i) {
                    if (i == 1 && std::fabs(parameters[1] - parameters[0]) <= 0.001f) {
                        continue;
                    }

                    const float parameterA = parameters[i];
                    const Vec3 pointA = segmentA.start + directionA * parameterA;
                    const SegmentPoint closestB =
                        closestPointOnSegmentWithParameter(segmentB, pointA);
                    const Vec3 delta = pointA - closestB.point;
                    const float distanceSquared = delta.lengthSquared();
                    const float radiusSum = capsuleA->radius + capsuleB->radius;
                    if (distanceSquared >= radiusSum * radiusSum) {
                        continue;
                    }

                    const float distance = std::sqrt(distanceSquared);
                    const Vec3 normal =
                        distance > 0.0001f ? delta / distance : referenceContact.normal;
                    Contact contact = referenceContact;
                    contact.point =
                        (pointA - normal * capsuleA->radius +
                         closestB.point + normal * capsuleB->radius) *
                        0.5f;
                    contact.normal = normal;
                    contact.penetrationDepth = radiusSum - distance;
                    contact.feature = capsuleCapsuleFeature(parameterA, closestB.parameter);
                    addUniqueContact(contacts, contact);
                }
            }
        }
    }

    if (contacts.size() == firstContact) {
        contacts.push_back(referenceContact);
    }

    normalizeContactWeights(contacts, firstContact);
}

bool appendBoxBoxFaceClippedContacts(RigidBody& bodyA,
                                     RigidBody& bodyB,
                                     const Contact& referenceContact,
                                     std::vector<Contact>& contacts) {
    const auto boxA = std::static_pointer_cast<BoxShape>(bodyA.getShape());
    const auto boxB = std::static_pointer_cast<BoxShape>(bodyB.getShape());
    const Vec3 normal = referenceContact.normal.normalized();

    const FaceInfo faceOnA = selectFace(bodyA, -normal);
    const FaceInfo faceOnB = selectFace(bodyB, normal);
    constexpr float minFaceAlignment = 0.707f;

    if (std::max(faceOnA.alignment, faceOnB.alignment) < minFaceAlignment) {
        return false;
    }

    RigidBody* referenceBody = &bodyB;
    RigidBody* incidentBody = &bodyA;
    std::shared_ptr<BoxShape> referenceBox = boxB;
    std::shared_ptr<BoxShape> incidentBox = boxA;
    FaceInfo referenceFace = faceOnB;

    constexpr float referenceFaceTieTolerance = 0.001f;
    if (faceOnA.alignment > faceOnB.alignment + referenceFaceTieTolerance) {
        referenceBody = &bodyA;
        incidentBody = &bodyB;
        referenceBox = boxA;
        incidentBox = boxB;
        referenceFace = faceOnA;
    }

    const Vec3 referenceOutwardNormal = faceNormalWorld(*referenceBody, referenceFace);
    const FaceInfo incidentFace = selectFace(*incidentBody, -referenceOutwardNormal);
    std::vector<ClipVertex> polygon =
        faceVerticesInReferenceLocal(*incidentBody, *incidentBox, incidentFace, *referenceBody);

    const std::array<int, 2> tangents = tangentAxesForFace(referenceFace.axis);
    for (const int tangentAxis : tangents) {
        const float limit = halfExtentComponent(*referenceBox, tangentAxis);
        polygon = clipPolygonAgainstAxis(polygon, tangentAxis, limit, true);
        polygon = clipPolygonAgainstAxis(polygon, tangentAxis, -limit, false);
        if (polygon.empty()) {
            return false;
        }
    }

    const std::size_t firstContact = contacts.size();
    const float referenceFaceOffset =
        referenceFace.sign * halfExtentComponent(*referenceBox, referenceFace.axis);

    for (const ClipVertex& clippedVertex : polygon) {
        const Vec3& localPoint = clippedVertex.point;
        const float signedDepth =
            halfExtentComponent(*referenceBox, referenceFace.axis) -
            referenceFace.sign * component(localPoint, referenceFace.axis);
        if (signedDepth < -0.0001f) {
            continue;
        }

        Contact contact = referenceContact;
        const Vec3 projectedLocalPoint =
            withComponent(localPoint, referenceFace.axis, referenceFaceOffset);
        contact.point = boxLocalToWorld(*referenceBody, projectedLocalPoint);
        contact.penetrationDepth = std::max(0.0f, signedDepth);
        const int referenceFeature =
            boxFeatureOnReferenceFace(projectedLocalPoint, *referenceBox, referenceFace);
        const int incidentFeature =
            clippedVertex.featureCode >= 0
                ? clippedVertex.featureCode
                : boxFaceFeatureCode(incidentFace);
        contact.feature = ContactFeature{
            ContactFeatureType::BoxBoxFace,
            referenceBody == &bodyA ? referenceFeature : incidentFeature,
            referenceBody == &bodyA ? incidentFeature : referenceFeature,
            referenceBody == &bodyA ? 0 : 1,
            boxFaceId(incidentFace)
        };
        addUniqueContact(contacts, contact);
    }

    if (contacts.size() == firstContact) {
        return false;
    }

    normalizeContactWeights(contacts, firstContact);
    return true;
}

bool appendBoxBoxEdgeEdgeContact(RigidBody& bodyA,
                                 RigidBody& bodyB,
                                 const Contact& referenceContact,
                                 const BoxBoxAxisInfo& axisInfo,
                                 std::vector<Contact>& contacts) {
    if (axisInfo.type != BoxBoxAxisType::EdgeEdge) {
        return false;
    }

    const auto boxA = std::static_pointer_cast<BoxShape>(bodyA.getShape());
    const auto boxB = std::static_pointer_cast<BoxShape>(bodyB.getShape());
    const Segment edgeA =
        boxSupportEdgeAgainstNormal(bodyA, *boxA, axisInfo.axisA, referenceContact.normal);
    const Segment edgeB =
        boxSupportEdgeAgainstNormal(bodyB, *boxB, axisInfo.axisB, -referenceContact.normal);
    const int edgeIdA =
        boxSupportEdgeIdAgainstNormal(bodyA, *boxA, axisInfo.axisA, referenceContact.normal);
    const int edgeIdB =
        boxSupportEdgeIdAgainstNormal(bodyB, *boxB, axisInfo.axisB, -referenceContact.normal);

    Vec3 pointA;
    Vec3 pointB;
    closestPointsBetweenSegments(edgeA, edgeB, pointA, pointB);

    Contact contact = referenceContact;
    contact.point = (pointA + pointB) * 0.5f;
    contact.weight = 1.0f;
    contact.feature = ContactFeature{
        ContactFeatureType::BoxBoxEdge,
        edgeIdA,
        edgeIdB,
        -1,
        -1
    };
    contacts.push_back(contact);
    return true;
}

void appendBoxBoxContacts(RigidBody& bodyA,
                          RigidBody& bodyB,
                          const Contact& referenceContact,
                          const BoxBoxAxisInfo& axisInfo,
                          std::vector<Contact>& contacts) {
    if (appendBoxBoxEdgeEdgeContact(bodyA, bodyB, referenceContact, axisInfo, contacts)) {
        return;
    }

    if (appendBoxBoxFaceClippedContacts(bodyA, bodyB, referenceContact, contacts)) {
        return;
    }

    const auto boxA = std::static_pointer_cast<BoxShape>(bodyA.getShape());
    const auto boxB = std::static_pointer_cast<BoxShape>(bodyB.getShape());
    const std::size_t firstContact = contacts.size();

    const std::array<Vec3, 8> localCornersA = boxLocalCorners(*boxA);
    const std::array<Vec3, 8> localCornersB = boxLocalCorners(*boxB);

    for (const Vec3& localCorner : localCornersA) {
        const Vec3 corner = boxLocalToWorld(bodyA, localCorner);
        if (!pointInsideBox(corner, bodyB, *boxB)) {
            continue;
        }

        Contact contact = referenceContact;
        contact.point = corner;
        contact.feature = ContactFeature{
            ContactFeatureType::BoxBoxCorner,
            boxCornerId(localCorner),
            -1,
            0,
            -1
        };
        addUniqueContact(contacts, contact);
    }

    for (const Vec3& localCorner : localCornersB) {
        const Vec3 corner = boxLocalToWorld(bodyB, localCorner);
        if (!pointInsideBox(corner, bodyA, *boxA)) {
            continue;
        }

        Contact contact = referenceContact;
        contact.point = corner;
        contact.feature = ContactFeature{
            ContactFeatureType::BoxBoxCorner,
            -1,
            boxCornerId(localCorner),
            1,
            -1
        };
        addUniqueContact(contacts, contact);
    }

    if (contacts.size() == firstContact) {
        contacts.push_back(referenceContact);
    }

    normalizeContactWeights(contacts, firstContact);
}

bool detectBoxBoxContactInfo(RigidBody& bodyA,
                             RigidBody& bodyB,
                             BoxBoxContactInfo& outInfo) {
    if ((bodyA.isStatic() && bodyB.isStatic()) || !bodyA.getShape() || !bodyB.getShape()) {
        return false;
    }

    if (bodyA.getShape()->getType() != ShapeType::Box ||
        bodyB.getShape()->getType() != ShapeType::Box) {
        return false;
    }

    const auto boxA = std::static_pointer_cast<BoxShape>(bodyA.getShape());
    const auto boxB = std::static_pointer_cast<BoxShape>(bodyB.getShape());
    const Vec3 delta = bodyA.getPosition() - bodyB.getPosition();
    const Vec3 axesA[3] = {
        boxAxisX(bodyA),
        boxAxisY(bodyA),
        boxAxisZ(bodyA)
    };
    const Vec3 axesB[3] = {
        boxAxisX(bodyB),
        boxAxisY(bodyB),
        boxAxisZ(bodyB)
    };

    float penetrationDepth = 0.0f;
    Vec3 normal(1.0f, 0.0f, 0.0f);
    BoxBoxAxisInfo axisInfo;
    bool hasAxis = false;

    const auto testAxis = [&](const Vec3& axis, const BoxBoxAxisInfo& candidateInfo) {
        float axisOverlap = hasAxis ? penetrationDepth : 0.0f;
        Vec3 axisNormalValue = normal;
        if (!hasAxis) {
            axisOverlap = 3.402823466e+38f;
        }

        if (!testObbAxis(bodyA, *boxA, bodyB, *boxB, axis, axisOverlap, axisNormalValue)) {
            return false;
        }

        if (!hasAxis || axisOverlap < penetrationDepth) {
            hasAxis = true;
            penetrationDepth = axisOverlap;
            normal = axisNormalValue;
            axisInfo = candidateInfo;
        }

        return true;
    };

    for (int i = 0; i < 3; ++i) {
        if (!testAxis(axesA[i], BoxBoxAxisInfo{BoxBoxAxisType::FaceA, i, -1})) {
            return false;
        }
    }

    for (int i = 0; i < 3; ++i) {
        if (!testAxis(axesB[i], BoxBoxAxisInfo{BoxBoxAxisType::FaceB, -1, i})) {
            return false;
        }
    }

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (!testAxis(axesA[i].cross(axesB[j]),
                          BoxBoxAxisInfo{BoxBoxAxisType::EdgeEdge, i, j})) {
                return false;
            }
        }
    }

    if (!hasAxis) {
        return false;
    }

    if (normal.dot(delta) < 0.0f) {
        normal = -normal;
    }

    outInfo.contact.bodyA = &bodyA;
    outInfo.contact.bodyB = &bodyB;
    outInfo.contact.point =
        (boxSupportPointAgainstNormal(bodyA, *boxA, normal) +
         boxSupportPointAgainstNormal(bodyB, *boxB, -normal)) *
        0.5f;
    outInfo.contact.normal = normal;
    outInfo.contact.penetrationDepth = penetrationDepth;
    outInfo.axis = axisInfo;
    return true;
}

} // namespace

bool detectContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact) {
    if (!bodyA.getShape() || !bodyB.getShape()) {
        return false;
    }

    const ShapeType typeA = bodyA.getShape()->getType();
    const ShapeType typeB = bodyB.getShape()->getType();

    if (typeA == ShapeType::Sphere && typeB == ShapeType::Sphere) {
        return detectSphereSphereContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Sphere && typeB == ShapeType::Plane) {
        return detectSpherePlaneContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Plane && typeB == ShapeType::Sphere) {
        return detectSpherePlaneContact(bodyB, bodyA, outContact);
    }

    if (typeA == ShapeType::Sphere && typeB == ShapeType::Box) {
        return detectSphereBoxContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Box && typeB == ShapeType::Sphere) {
        return detectSphereBoxContact(bodyB, bodyA, outContact);
    }

    if (typeA == ShapeType::Sphere && typeB == ShapeType::Capsule) {
        return detectSphereCapsuleContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Capsule && typeB == ShapeType::Sphere) {
        return detectSphereCapsuleContact(bodyB, bodyA, outContact);
    }

    if (typeA == ShapeType::Box && typeB == ShapeType::Plane) {
        return detectBoxPlaneContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Plane && typeB == ShapeType::Box) {
        return detectBoxPlaneContact(bodyB, bodyA, outContact);
    }

    if (typeA == ShapeType::Box && typeB == ShapeType::Box) {
        return detectBoxBoxContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Capsule && typeB == ShapeType::Plane) {
        return detectCapsulePlaneContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Plane && typeB == ShapeType::Capsule) {
        return detectCapsulePlaneContact(bodyB, bodyA, outContact);
    }

    if (typeA == ShapeType::Capsule && typeB == ShapeType::Box) {
        return detectCapsuleBoxContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Box && typeB == ShapeType::Capsule) {
        return detectCapsuleBoxContact(bodyB, bodyA, outContact);
    }

    if (typeA == ShapeType::Capsule && typeB == ShapeType::Capsule) {
        return detectCapsuleCapsuleContact(bodyA, bodyB, outContact);
    }

    return false;
}

void detectContacts(RigidBody& bodyA, RigidBody& bodyB, std::vector<Contact>& contacts) {
    if (!bodyA.getShape() || !bodyB.getShape()) {
        return;
    }

    const std::size_t firstContact = contacts.size();
    const auto finishManifold = [&]() {
        reduceContactRange(contacts, firstContact);
    };
    const ShapeType typeA = bodyA.getShape()->getType();
    const ShapeType typeB = bodyB.getShape()->getType();

    if (typeA == ShapeType::Box && typeB == ShapeType::Plane) {
        Contact contact;
        if (detectBoxPlaneContact(bodyA, bodyB, contact)) {
            appendBoxPlaneContacts(bodyA, bodyB, contact, contacts);
        }
        finishManifold();
        return;
    }

    if (typeA == ShapeType::Plane && typeB == ShapeType::Box) {
        Contact contact;
        if (detectBoxPlaneContact(bodyB, bodyA, contact)) {
            appendBoxPlaneContacts(bodyB, bodyA, contact, contacts);
        }
        finishManifold();
        return;
    }

    if (typeA == ShapeType::Capsule && typeB == ShapeType::Plane) {
        Contact contact;
        if (detectCapsulePlaneContact(bodyA, bodyB, contact)) {
            appendCapsulePlaneContacts(bodyA, bodyB, contact, contacts);
        }
        finishManifold();
        return;
    }

    if (typeA == ShapeType::Plane && typeB == ShapeType::Capsule) {
        Contact contact;
        if (detectCapsulePlaneContact(bodyB, bodyA, contact)) {
            appendCapsulePlaneContacts(bodyB, bodyA, contact, contacts);
        }
        finishManifold();
        return;
    }

    if (typeA == ShapeType::Capsule && typeB == ShapeType::Box) {
        Contact contact;
        if (detectCapsuleBoxContact(bodyA, bodyB, contact)) {
            appendCapsuleBoxContacts(bodyA, bodyB, contact, contacts);
        }
        finishManifold();
        return;
    }

    if (typeA == ShapeType::Box && typeB == ShapeType::Capsule) {
        Contact contact;
        if (detectCapsuleBoxContact(bodyB, bodyA, contact)) {
            appendCapsuleBoxContacts(bodyB, bodyA, contact, contacts);
        }
        finishManifold();
        return;
    }

    if (typeA == ShapeType::Capsule && typeB == ShapeType::Capsule) {
        Contact contact;
        if (detectCapsuleCapsuleContact(bodyA, bodyB, contact)) {
            appendCapsuleCapsuleContacts(bodyA, bodyB, contact, contacts);
        }
        finishManifold();
        return;
    }

    if (typeA == ShapeType::Box && typeB == ShapeType::Box) {
        BoxBoxContactInfo contactInfo;
        if (detectBoxBoxContactInfo(bodyA, bodyB, contactInfo)) {
            appendBoxBoxContacts(bodyA, bodyB, contactInfo.contact, contactInfo.axis, contacts);
        }
        finishManifold();
        return;
    }

    Contact contact;
    if (detectContact(bodyA, bodyB, contact)) {
        contacts.push_back(contact);
    }
    finishManifold();
}

bool detectSphereSphereContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact) {
    if ((bodyA.isStatic() && bodyB.isStatic()) || !bodyA.getShape() || !bodyB.getShape()) {
        return false;
    }

    if (bodyA.getShape()->getType() != ShapeType::Sphere ||
        bodyB.getShape()->getType() != ShapeType::Sphere) {
        return false;
    }

    const auto sphereA = std::static_pointer_cast<SphereShape>(bodyA.getShape());
    const auto sphereB = std::static_pointer_cast<SphereShape>(bodyB.getShape());
    const Vec3 delta = bodyA.getPosition() - bodyB.getPosition();
    const float distanceSquared = delta.lengthSquared();
    const float radiusSum = sphereA->radius + sphereB->radius;

    if (distanceSquared >= radiusSum * radiusSum) {
        return false;
    }

    const float distance = std::sqrt(distanceSquared);
    const Vec3 normal = distance > 0.0001f
        ? delta / distance
        : Vec3(0.0f, 1.0f, 0.0f);

    outContact.bodyA = &bodyA;
    outContact.bodyB = &bodyB;
    outContact.point =
        (bodyA.getPosition() - normal * sphereA->radius +
         bodyB.getPosition() + normal * sphereB->radius) *
        0.5f;
    outContact.normal = normal;
    outContact.penetrationDepth = radiusSum - distance;
    outContact.feature = ContactFeature{ContactFeatureType::SphereSphere, 0, 0, -1, -1};
    return true;
}

bool detectSpherePlaneContact(RigidBody& sphereBody, RigidBody& planeBody, Contact& outContact) {
    if (sphereBody.isStatic() || !sphereBody.getShape() || !planeBody.getShape()) {
        return false;
    }

    if (sphereBody.getShape()->getType() != ShapeType::Sphere ||
        planeBody.getShape()->getType() != ShapeType::Plane) {
        return false;
    }

    const auto sphere = std::static_pointer_cast<SphereShape>(sphereBody.getShape());
    const auto plane = std::static_pointer_cast<PlaneShape>(planeBody.getShape());
    const float signedDistance = sphereBody.getPosition().dot(plane->normal) - plane->offset;

    if (signedDistance >= sphere->radius) {
        return false;
    }

    outContact.bodyA = &sphereBody;
    outContact.bodyB = &planeBody;
    outContact.point = sphereBody.getPosition() - plane->normal * signedDistance;
    outContact.normal = plane->normal;
    outContact.penetrationDepth = sphere->radius - signedDistance;
    outContact.feature = ContactFeature{ContactFeatureType::SpherePlane, 0, 0, -1, -1};
    return true;
}

bool detectSphereBoxContact(RigidBody& sphereBody, RigidBody& boxBody, Contact& outContact) {
    if ((sphereBody.isStatic() && boxBody.isStatic()) || !sphereBody.getShape() || !boxBody.getShape()) {
        return false;
    }

    if (sphereBody.getShape()->getType() != ShapeType::Sphere ||
        boxBody.getShape()->getType() != ShapeType::Box) {
        return false;
    }

    const auto sphere = std::static_pointer_cast<SphereShape>(sphereBody.getShape());
    const auto box = std::static_pointer_cast<BoxShape>(boxBody.getShape());
    const Vec3 sphereCenter = sphereBody.getPosition();
    const Vec3 local = worldToBoxLocal(boxBody, sphereCenter);

    const Vec3 closestLocalPoint(
        clampFloat(local.x, -box->halfExtents.x, box->halfExtents.x),
        clampFloat(local.y, -box->halfExtents.y, box->halfExtents.y),
        clampFloat(local.z, -box->halfExtents.z, box->halfExtents.z));
    const Vec3 closestPoint = boxLocalToWorld(boxBody, closestLocalPoint);

    const Vec3 delta = sphereCenter - closestPoint;
    const float distanceSquared = delta.lengthSquared();

    if (distanceSquared > 0.000001f) {
        if (distanceSquared >= sphere->radius * sphere->radius) {
            return false;
        }

        const float distance = std::sqrt(distanceSquared);
        outContact.bodyA = &sphereBody;
        outContact.bodyB = &boxBody;
        outContact.point = closestPoint;
        outContact.normal = delta / distance;
        outContact.penetrationDepth = sphere->radius - distance;
        outContact.feature = ContactFeature{
            ContactFeatureType::SphereBox,
            0,
            boxFeatureAtClosestPoint(closestLocalPoint, *box),
            -1,
            -1
        };
        return true;
    }

    const float overlapX = box->halfExtents.x - std::fabs(local.x);
    const float overlapY = box->halfExtents.y - std::fabs(local.y);
    const float overlapZ = box->halfExtents.z - std::fabs(local.z);

    Vec3 localNormal = axisNormal(local.x, Vec3(1.0f, 0.0f, 0.0f));
    float nearestFaceDistance = overlapX;
    Vec3 contactLocalPoint = local;
    contactLocalPoint.x = localNormal.x * box->halfExtents.x;

    if (overlapY < nearestFaceDistance) {
        localNormal = axisNormal(local.y, Vec3(0.0f, 1.0f, 0.0f));
        nearestFaceDistance = overlapY;
        contactLocalPoint = local;
        contactLocalPoint.y = localNormal.y * box->halfExtents.y;
    }

    if (overlapZ < nearestFaceDistance) {
        localNormal = axisNormal(local.z, Vec3(0.0f, 0.0f, 1.0f));
        nearestFaceDistance = overlapZ;
        contactLocalPoint = local;
        contactLocalPoint.z = localNormal.z * box->halfExtents.z;
    }

    const Vec3 normal = boxBody.getOrientation().rotate(localNormal).normalized();

    outContact.bodyA = &sphereBody;
    outContact.bodyB = &boxBody;
    outContact.point = boxLocalToWorld(boxBody, contactLocalPoint);
    outContact.normal = normal;
    outContact.penetrationDepth = sphere->radius + nearestFaceDistance;
    outContact.feature = ContactFeature{
        ContactFeatureType::SphereBox,
        0,
        boxFeatureAtClosestPoint(contactLocalPoint, *box),
        -1,
        -1
    };
    return true;
}

bool detectSphereCapsuleContact(RigidBody& sphereBody,
                                RigidBody& capsuleBody,
                                Contact& outContact) {
    if ((sphereBody.isStatic() && capsuleBody.isStatic()) ||
        !sphereBody.getShape() ||
        !capsuleBody.getShape()) {
        return false;
    }

    if (sphereBody.getShape()->getType() != ShapeType::Sphere ||
        capsuleBody.getShape()->getType() != ShapeType::Capsule) {
        return false;
    }

    const auto sphere = std::static_pointer_cast<SphereShape>(sphereBody.getShape());
    const auto capsule = std::static_pointer_cast<CapsuleShape>(capsuleBody.getShape());
    const Segment segment = capsuleSegment(capsuleBody, *capsule);
    const Vec3 sphereCenter = sphereBody.getPosition();
    const SegmentPoint closest = closestPointOnSegmentWithParameter(segment, sphereCenter);
    const Vec3 delta = sphereCenter - closest.point;
    const float distanceSquared = delta.lengthSquared();
    const float radiusSum = sphere->radius + capsule->radius;

    if (distanceSquared >= radiusSum * radiusSum) {
        return false;
    }

    const float distance = std::sqrt(distanceSquared);
    const Vec3 fallback = sphereCenter - capsuleBody.getPosition();
    const Vec3 normal =
        distance > 0.0001f
            ? delta / distance
            : (fallback.lengthSquared() > 0.0001f ? fallback.normalized() : Vec3(1.0f, 0.0f, 0.0f));

    outContact.bodyA = &sphereBody;
    outContact.bodyB = &capsuleBody;
    outContact.point =
        (sphereCenter - normal * sphere->radius +
         closest.point + normal * capsule->radius) *
        0.5f;
    outContact.normal = normal;
    outContact.penetrationDepth = radiusSum - distance;
    outContact.feature = ContactFeature{
        ContactFeatureType::SphereCapsule,
        0,
        capsuleFeatureAtParameter(closest.parameter),
        -1,
        -1
    };
    return true;
}

bool detectCapsulePlaneContact(RigidBody& capsuleBody,
                               RigidBody& planeBody,
                               Contact& outContact) {
    if (capsuleBody.isStatic() || !capsuleBody.getShape() || !planeBody.getShape()) {
        return false;
    }

    if (capsuleBody.getShape()->getType() != ShapeType::Capsule ||
        planeBody.getShape()->getType() != ShapeType::Plane) {
        return false;
    }

    const auto capsule = std::static_pointer_cast<CapsuleShape>(capsuleBody.getShape());
    const auto plane = std::static_pointer_cast<PlaneShape>(planeBody.getShape());
    const Segment segment = capsuleSegment(capsuleBody, *capsule);
    const float distanceA = segment.start.dot(plane->normal) - plane->offset;
    const float distanceB = segment.end.dot(plane->normal) - plane->offset;
    const bool useStart = distanceA <= distanceB;
    const float signedDistance = useStart ? distanceA : distanceB;

    if (signedDistance >= capsule->radius) {
        return false;
    }

    const Vec3 capsulePoint = useStart ? segment.start : segment.end;
    outContact.bodyA = &capsuleBody;
    outContact.bodyB = &planeBody;
    outContact.point = capsulePoint - plane->normal * signedDistance;
    outContact.normal = plane->normal;
    outContact.penetrationDepth = capsule->radius - signedDistance;
    outContact.feature = capsulePlaneFeature(useStart ? 0.0f : 1.0f);
    return true;
}

bool detectCapsuleBoxContact(RigidBody& capsuleBody,
                             RigidBody& boxBody,
                             Contact& outContact) {
    if ((capsuleBody.isStatic() && boxBody.isStatic()) ||
        !capsuleBody.getShape() ||
        !boxBody.getShape()) {
        return false;
    }

    if (capsuleBody.getShape()->getType() != ShapeType::Capsule ||
        boxBody.getShape()->getType() != ShapeType::Box) {
        return false;
    }

    const auto capsule = std::static_pointer_cast<CapsuleShape>(capsuleBody.getShape());
    const auto box = std::static_pointer_cast<BoxShape>(boxBody.getShape());
    const Segment worldSegment = capsuleSegment(capsuleBody, *capsule);
    const Segment localSegment{
        worldToBoxLocal(boxBody, worldSegment.start),
        worldToBoxLocal(boxBody, worldSegment.end)
    };
    const SegmentAabbClosestPoints closest =
        closestPointsBetweenSegmentAndLocalAabb(localSegment, box->halfExtents);

    if (closest.distanceSquared >= capsule->radius * capsule->radius) {
        return false;
    }

    Vec3 localNormal;
    Vec3 contactLocalPoint = closest.boxPoint;
    float penetrationDepth = 0.0f;

    if (closest.distanceSquared > 0.000001f) {
        const float distance = std::sqrt(closest.distanceSquared);
        localNormal = (closest.segmentPoint - closest.boxPoint) / distance;
        penetrationDepth = capsule->radius - distance;
    } else {
        const Vec3 local = closest.segmentPoint;
        const float overlapX = box->halfExtents.x - std::fabs(local.x);
        const float overlapY = box->halfExtents.y - std::fabs(local.y);
        const float overlapZ = box->halfExtents.z - std::fabs(local.z);

        localNormal = axisNormal(local.x, Vec3(1.0f, 0.0f, 0.0f));
        float nearestFaceDistance = overlapX;
        contactLocalPoint = local;
        contactLocalPoint.x = localNormal.x * box->halfExtents.x;

        if (overlapY < nearestFaceDistance) {
            localNormal = axisNormal(local.y, Vec3(0.0f, 1.0f, 0.0f));
            nearestFaceDistance = overlapY;
            contactLocalPoint = local;
            contactLocalPoint.y = localNormal.y * box->halfExtents.y;
        }

        if (overlapZ < nearestFaceDistance) {
            localNormal = axisNormal(local.z, Vec3(0.0f, 0.0f, 1.0f));
            nearestFaceDistance = overlapZ;
            contactLocalPoint = local;
            contactLocalPoint.z = localNormal.z * box->halfExtents.z;
        }

        penetrationDepth = capsule->radius + nearestFaceDistance;
    }

    const Vec3 normal = boxBody.getOrientation().rotate(localNormal).normalized();
    outContact.bodyA = &capsuleBody;
    outContact.bodyB = &boxBody;
    outContact.point = boxLocalToWorld(boxBody, contactLocalPoint);
    outContact.normal = normal;
    outContact.penetrationDepth = penetrationDepth;
    outContact.feature =
        capsuleBoxFeature(closest.segmentT, boxFeatureAtClosestPoint(contactLocalPoint, *box));
    return true;
}

bool detectCapsuleCapsuleContact(RigidBody& bodyA,
                                 RigidBody& bodyB,
                                 Contact& outContact) {
    if ((bodyA.isStatic() && bodyB.isStatic()) || !bodyA.getShape() || !bodyB.getShape()) {
        return false;
    }

    if (bodyA.getShape()->getType() != ShapeType::Capsule ||
        bodyB.getShape()->getType() != ShapeType::Capsule) {
        return false;
    }

    const auto capsuleA = std::static_pointer_cast<CapsuleShape>(bodyA.getShape());
    const auto capsuleB = std::static_pointer_cast<CapsuleShape>(bodyB.getShape());
    const SegmentClosestPoints closest = closestPointsBetweenSegmentsWithParameters(
        capsuleSegment(bodyA, *capsuleA),
        capsuleSegment(bodyB, *capsuleB));

    const Vec3 delta = closest.pointA - closest.pointB;
    const float distanceSquared = delta.lengthSquared();
    const float radiusSum = capsuleA->radius + capsuleB->radius;
    if (distanceSquared >= radiusSum * radiusSum) {
        return false;
    }

    const float distance = std::sqrt(distanceSquared);
    const Vec3 fallback = bodyA.getPosition() - bodyB.getPosition();
    const Vec3 normal =
        distance > 0.0001f
            ? delta / distance
            : (fallback.lengthSquared() > 0.0001f ? fallback.normalized() : Vec3(1.0f, 0.0f, 0.0f));

    outContact.bodyA = &bodyA;
    outContact.bodyB = &bodyB;
    outContact.point =
        (closest.pointA - normal * capsuleA->radius +
         closest.pointB + normal * capsuleB->radius) *
        0.5f;
    outContact.normal = normal;
    outContact.penetrationDepth = radiusSum - distance;
    outContact.feature = capsuleCapsuleFeature(closest.parameterA, closest.parameterB);
    return true;
}

bool detectBoxPlaneContact(RigidBody& boxBody, RigidBody& planeBody, Contact& outContact) {
    if (boxBody.isStatic() || !boxBody.getShape() || !planeBody.getShape()) {
        return false;
    }

    if (boxBody.getShape()->getType() != ShapeType::Box ||
        planeBody.getShape()->getType() != ShapeType::Plane) {
        return false;
    }

    const auto box = std::static_pointer_cast<BoxShape>(boxBody.getShape());
    const auto plane = std::static_pointer_cast<PlaneShape>(planeBody.getShape());
    const float signedDistance = boxBody.getPosition().dot(plane->normal) - plane->offset;
    const float supportRadius = boxSupportRadiusAlongNormal(boxBody, *box, plane->normal);

    if (signedDistance >= supportRadius) {
        return false;
    }

    outContact.bodyA = &boxBody;
    outContact.bodyB = &planeBody;
    const Vec3 supportPoint = boxSupportPointAgainstNormal(boxBody, *box, plane->normal);
    const float supportSignedDistance = supportPoint.dot(plane->normal) - plane->offset;
    outContact.point = supportPoint - plane->normal * supportSignedDistance;
    outContact.normal = plane->normal;
    outContact.penetrationDepth = supportRadius - signedDistance;
    outContact.feature = ContactFeature{ContactFeatureType::BoxPlaneCorner, -1, 0, -1, -1};
    return true;
}

bool detectBoxBoxContact(RigidBody& bodyA, RigidBody& bodyB, Contact& outContact) {
    BoxBoxContactInfo contactInfo;
    if (!detectBoxBoxContactInfo(bodyA, bodyB, contactInfo)) {
        return false;
    }

    outContact = contactInfo.contact;
    return true;
}

} // namespace mpe
