#include "mpe/Collision/CollisionDetection.h"

#include <algorithm>
#include <array>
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

std::array<Vec3, 8> boxCornersWorld(const RigidBody& boxBody, const BoxShape& box) {
    const Vec3 half = box.halfExtents;
    const std::array<Vec3, 8> localCorners = {
        Vec3(-half.x, -half.y, -half.z),
        Vec3(half.x, -half.y, -half.z),
        Vec3(half.x, half.y, -half.z),
        Vec3(-half.x, half.y, -half.z),
        Vec3(-half.x, -half.y, half.z),
        Vec3(half.x, -half.y, half.z),
        Vec3(half.x, half.y, half.z),
        Vec3(-half.x, half.y, half.z)
    };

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

std::vector<Vec3> faceVerticesWorld(const RigidBody& boxBody, const BoxShape& box, const FaceInfo& face) {
    const std::array<int, 2> tangents = tangentAxesForFace(face.axis);
    const float faceOffset = face.sign * halfExtentComponent(box, face.axis);
    const float tangent0 = halfExtentComponent(box, tangents[0]);
    const float tangent1 = halfExtentComponent(box, tangents[1]);

    std::vector<Vec3> vertices;
    vertices.reserve(4);

    const float signs[4][2] = {
        {-1.0f, -1.0f},
        {1.0f, -1.0f},
        {1.0f, 1.0f},
        {-1.0f, 1.0f}
    };

    for (const auto& tangentSign : signs) {
        Vec3 local;
        local = withComponent(local, face.axis, faceOffset);
        local = withComponent(local, tangents[0], tangentSign[0] * tangent0);
        local = withComponent(local, tangents[1], tangentSign[1] * tangent1);
        vertices.push_back(boxLocalToWorld(boxBody, local));
    }

    return vertices;
}

std::vector<Vec3> clipPolygonAgainstAxis(const std::vector<Vec3>& polygon,
                                         int axis,
                                         float limit,
                                         bool keepLessOrEqual) {
    std::vector<Vec3> clipped;
    if (polygon.empty()) {
        return clipped;
    }

    const auto distanceToPlane = [&](const Vec3& point) {
        return keepLessOrEqual
            ? limit - component(point, axis)
            : component(point, axis) - limit;
    };

    Vec3 previous = polygon.back();
    float previousDistance = distanceToPlane(previous);
    bool previousInside = previousDistance >= -0.0001f;

    for (const Vec3& current : polygon) {
        const float currentDistance = distanceToPlane(current);
        const bool currentInside = currentDistance >= -0.0001f;

        if (currentInside != previousInside) {
            const float denominator = previousDistance - currentDistance;
            if (std::fabs(denominator) > 0.000001f) {
                const float t = previousDistance / denominator;
                clipped.push_back(previous + (current - previous) * t);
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

void closestPointsBetweenSegments(const Segment& segmentA,
                                  const Segment& segmentB,
                                  Vec3& outPointA,
                                  Vec3& outPointB) {
    constexpr float epsilon = 0.000001f;
    const Vec3 directionA = segmentA.end - segmentA.start;
    const Vec3 directionB = segmentB.end - segmentB.start;
    const Vec3 offset = segmentA.start - segmentB.start;
    const float lengthA = directionA.dot(directionA);
    const float lengthB = directionB.dot(directionB);

    float parameterA = 0.0f;
    float parameterB = 0.0f;

    if (lengthA <= epsilon && lengthB <= epsilon) {
        outPointA = segmentA.start;
        outPointB = segmentB.start;
        return;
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

    outPointA = segmentA.start + directionA * parameterA;
    outPointB = segmentB.start + directionB * parameterB;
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

void appendBoxPlaneContacts(RigidBody& boxBody,
                            RigidBody& planeBody,
                            const Contact& referenceContact,
                            std::vector<Contact>& contacts) {
    const auto box = std::static_pointer_cast<BoxShape>(boxBody.getShape());
    const auto plane = std::static_pointer_cast<PlaneShape>(planeBody.getShape());
    const std::size_t firstContact = contacts.size();

    for (const Vec3& corner : boxCornersWorld(boxBody, *box)) {
        const float signedDistance = corner.dot(plane->normal) - plane->offset;
        if (signedDistance > 0.0001f) {
            continue;
        }

        Contact contact = referenceContact;
        contact.point = corner - plane->normal * signedDistance;
        contact.penetrationDepth = std::max(0.0f, -signedDistance);
        addUniqueContact(contacts, contact);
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
    std::vector<Vec3> polygon;
    for (const Vec3& vertex : faceVerticesWorld(*incidentBody, *incidentBox, incidentFace)) {
        polygon.push_back(worldToBoxLocal(*referenceBody, vertex));
    }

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

    for (const Vec3& localPoint : polygon) {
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

    Vec3 pointA;
    Vec3 pointB;
    closestPointsBetweenSegments(edgeA, edgeB, pointA, pointB);

    Contact contact = referenceContact;
    contact.point = (pointA + pointB) * 0.5f;
    contact.weight = 1.0f;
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

    for (const Vec3& corner : boxCornersWorld(bodyA, *boxA)) {
        if (!pointInsideBox(corner, bodyB, *boxB)) {
            continue;
        }

        Contact contact = referenceContact;
        contact.point = corner;
        addUniqueContact(contacts, contact);
    }

    for (const Vec3& corner : boxCornersWorld(bodyB, *boxB)) {
        if (!pointInsideBox(corner, bodyA, *boxA)) {
            continue;
        }

        Contact contact = referenceContact;
        contact.point = corner;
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

    if (typeA == ShapeType::Box && typeB == ShapeType::Plane) {
        return detectBoxPlaneContact(bodyA, bodyB, outContact);
    }

    if (typeA == ShapeType::Plane && typeB == ShapeType::Box) {
        return detectBoxPlaneContact(bodyB, bodyA, outContact);
    }

    if (typeA == ShapeType::Box && typeB == ShapeType::Box) {
        return detectBoxBoxContact(bodyA, bodyB, outContact);
    }

    return false;
}

void detectContacts(RigidBody& bodyA, RigidBody& bodyB, std::vector<Contact>& contacts) {
    if (!bodyA.getShape() || !bodyB.getShape()) {
        return;
    }

    const ShapeType typeA = bodyA.getShape()->getType();
    const ShapeType typeB = bodyB.getShape()->getType();

    if (typeA == ShapeType::Box && typeB == ShapeType::Plane) {
        Contact contact;
        if (detectBoxPlaneContact(bodyA, bodyB, contact)) {
            appendBoxPlaneContacts(bodyA, bodyB, contact, contacts);
        }
        return;
    }

    if (typeA == ShapeType::Plane && typeB == ShapeType::Box) {
        Contact contact;
        if (detectBoxPlaneContact(bodyB, bodyA, contact)) {
            appendBoxPlaneContacts(bodyB, bodyA, contact, contacts);
        }
        return;
    }

    if (typeA == ShapeType::Box && typeB == ShapeType::Box) {
        BoxBoxContactInfo contactInfo;
        if (detectBoxBoxContactInfo(bodyA, bodyB, contactInfo)) {
            appendBoxBoxContacts(bodyA, bodyB, contactInfo.contact, contactInfo.axis, contacts);
        }
        return;
    }

    Contact contact;
    if (detectContact(bodyA, bodyB, contact)) {
        contacts.push_back(contact);
    }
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
