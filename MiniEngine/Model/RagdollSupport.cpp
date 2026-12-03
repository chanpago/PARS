#include "Ragdoll.h"
#include "PhysicsWorld.h"
#include "FootSupportHull.h"
#include <algorithm>
#include <cmath>

using namespace PARS;
using namespace physx;

std::vector<float> Ragdoll::ComputeSupportGeneralizedForce()
{
    m_SupportLoads = {};
#if defined(_M_X64)
    const unsigned count = m_Articulation ? 6 + m_Articulation->getDofs() : 0;
    std::vector<float> generalized(count, 0);
    if (!m_FootDrivenSupport || !m_Articulation || !m_ArticulationCache || !m_Articulation->getScene())
    {
        return generalized;
    }
    std::array<bool, 2> valid{};
    unsigned supports = 0;
    for (size_t side = 0; side < m_SupportContacts.size(); ++side)
    {
        const RagdollSupportContact& contact = m_SupportContacts[side];
        valid[side] = contact.grounded && contact.body >= 0 &&
            std::isfinite(contact.loadWeight) && contact.loadWeight > 0 &&
            std::isfinite(contact.maximumLoadFraction) && contact.maximumLoadFraction > 0 &&
            static_cast<size_t>(contact.body) < m_Bodies.size() && contact.position.isFinite() &&
            contact.normal.isFinite() && contact.normal.y >= .70710678f;
        if (valid[side])
        {
            ++supports;
        }
    }
    if (supports == 0)
    {
        return generalized;
    }
    Math::Vector3 center;
    float mass = 0;
    if (!GetCenterOfMass(center, mass))
    {
        return generalized;
    }
    if (supports == 2)
    {
        // 양발 사이로 투영한 COM에 따라 하중을 분담한다. 지면반력 측정값과는 별개의 목표값이다.
        const PxVec3 com(float(center.GetX()), float(center.GetY()), float(center.GetZ()));
        const float right = FootSupportLoadFraction(m_SupportContacts[0].position, m_SupportContacts[1].position, com);
        const float leftWeight = (1.0f - right) * PxClamp(m_SupportContacts[0].loadWeight, 0.0f, 1.0f);
        const float rightWeight = right * PxClamp(m_SupportContacts[1].loadWeight, 0.0f, 1.0f);
        const float totalWeight = leftWeight + rightWeight;
        if (totalWeight > 1e-6f)
        {
            m_SupportLoads.fractions = {leftWeight / totalWeight, rightWeight / totalWeight};
        }
        else
        {
            const float leftAvailability = PxClamp(m_SupportContacts[0].loadWeight, 0.0f, 1.0f);
            const float rightAvailability = PxClamp(m_SupportContacts[1].loadWeight, 0.0f, 1.0f);
            const float availability = leftAvailability + rightAvailability;
            m_SupportLoads.fractions = {leftAvailability / availability, rightAvailability / availability};
        }
    }
    else
    {
        m_SupportLoads.fractions = {valid[0] ? 1.0f : 0.0f, valid[1] ? 1.0f : 0.0f};
    }
    // 새로 닿은 발은 실측 하중까지만 맡고, 반대 발이 실제로 받을 수 있는 몫만 넘긴다.
    const float left = m_SupportLoads.fractions[0];
    const float right = m_SupportLoads.fractions[1];
    const float leftLimit = valid[0] ? PxClamp(m_SupportContacts[0].maximumLoadFraction, 0.0f, 1.0f) : 0.0f;
    const float rightLimit = valid[1] ? PxClamp(m_SupportContacts[1].maximumLoadFraction, 0.0f, 1.0f) : 0.0f;
    m_SupportLoads.fractions[0] = (std::min)(leftLimit, left + (std::max)(0.0f, right - rightLimit));
    m_SupportLoads.fractions[1] = (std::min)(rightLimit, right + (std::max)(0.0f, left - leftLimit));
    PxArticulationCache& cache = *m_ArticulationCache;
    PxU32 rows = 0, columns = 0;


    m_Articulation->computeDenseJacobian(cache, rows, columns);
    if (columns != count)
    {
        m_SupportLoads = {};
        return generalized;
    }
    const float weight = (std::max)(0.0f, -mass * m_Articulation->getScene()->getGravity().y);

    for (size_t side = 0; side < m_SupportContacts.size(); ++side)
    {
        if (!valid[side])
        {
            continue;
        }
        const RagdollSupportContact& contact = m_SupportContacts[side];
        const PxRigidBody& body = *m_Bodies[contact.body];
        const PxArticulationLink* link = body.is<PxArticulationLink>();
        if (!link || 6 * link->getLinkIndex() + 5 >= rows)
        {
            m_SupportLoads = {};
            return std::vector<float>(count, 0);
        }

        float verticalForce = weight * m_SupportLoads.fractions[side];
        PxVec3 frictionForce(0);
        PxVec3 frictionTorque(0);
        if (supports == 1 && std::isfinite(contact.measuredStanceForce) && contact.measuredStanceForce >= 0.0f)
        {
            verticalForce = contact.maximumLoadFraction < 1.0f ?
                (std::min)(verticalForce, contact.measuredStanceForce) : contact.measuredStanceForce;
            if (contact.measuredStanceForce > 0.0f && contact.measuredFrictionForce.isFinite() && contact.measuredFrictionTorque.isFinite())
            {
                const float scale = verticalForce / contact.measuredStanceForce;
                frictionForce = contact.measuredFrictionForce * scale;
                frictionTorque = contact.measuredFrictionTorque * scale;
            }
        }
        const PxVec3 force = contact.normal * (verticalForce / contact.normal.y) + frictionForce;
        const PxVec3 centerOfMass = (body.getGlobalPose() * body.getCMassLocalPose()).p;
        // 접촉 위치를 발 바디의 질량중심으로 옮기고, 분산된 마찰 앵커 자체의 모멘트도 포함한다.
        const PxVec3 torque = (contact.position - centerOfMass).cross(force) + frictionTorque;

        m_SupportLoads.forces[side] = force;
        if (weight > 0 && std::isfinite(contact.ankleDriveBoost))
        {
            // 예상 하중을 체중으로 정규화한다. 기존 관성 보상에 질량비를 중복 적용하지 않는다.
            m_SupportLoads.ankleDriveScales[side] +=
                PxClamp(contact.ankleDriveBoost, 0.0f, 1.0f) * m_SupportLoads.fractions[side];
        }
        const PxU32 firstRow = 6 * link->getLinkIndex();
        for (unsigned column = 0; column < count; ++column)
        {
            for (unsigned axis = 0; axis < 3; ++axis)
            {
                generalized[column] += cache.denseJacobian[(firstRow + axis) * count + column] * force[axis] +
                    cache.denseJacobian[(firstRow + 3 + axis) * count + column] * torque[axis];
            }
        }
    }
    // 이 힘을 바디에 가하지 않는다. 예상 지면반력 J^T F를 역동역학에서 빼 관절 토크만 계산한다.
    return generalized;
#else
    return {};
#endif
}
