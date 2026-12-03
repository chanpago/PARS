#include "PhysicsWorld.h"
#include "FramePerformance.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include <cmath>
#include <algorithm>
#include <functional>

using namespace physx;

namespace
{
    constexpr float MinimumGroundNormalY = .70710678f;

    template<class T>
    void Release(T*& object)
    {
        if (object)
        {
            object->release();
            object = nullptr;
        }
    }

    PxFilterFlags ContactFilter(PxFilterObjectAttributes attributes0, PxFilterData data0,
        PxFilterObjectAttributes attributes1, PxFilterData data1, PxPairFlags& pairFlags,
        const void* constantBlock, PxU32 constantBlockSize)
    {
        const bool capsule0 = (data0.word3 & PhysicsWorld::CharacterCapsuleFilterFlag) != 0;
        const bool capsule1 = (data1.word3 & PhysicsWorld::CharacterCapsuleFilterFlag) != 0;
        if (capsule0 || capsule1)
        {
            const PxFilterData& target = capsule0 ? data1 : data0;
            // 자기 몸, 하체, 환경과 캡슐끼리의 중복 접촉은 만들지 않는다.
            if (capsule0 == capsule1 || data0.word2 == data1.word2 ||
                !(target.word3 & PhysicsWorld::CharacterImpactTargetFilterFlag))
            {
                return PxFilterFlag::eSUPPRESS;
            }
            pairFlags = PxPairFlag::eCONTACT_DEFAULT | PxPairFlag::eNOTIFY_CONTACT_POINTS | PxPairFlag::ePRE_SOLVER_VELOCITY |
                PxPairFlag::eNOTIFY_TOUCH_FOUND | PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_TOUCH_LOST;
            return PxFilterFlag::eDEFAULT;
        }
        if ((data0.word3 & PhysicsWorld::CharacterImpactFilterFlag) &&
            (data1.word3 & PhysicsWorld::CharacterImpactFilterFlag) && data0.word2 != data1.word2 &&
            ((data0.word3 | data1.word3) & PhysicsWorld::CharacterCapsuleOwnerFilterFlag))
        {
            return PxFilterFlag::eSUPPRESS;
        }
        const PxFilterFlags flags = PxDefaultSimulationFilterShader(attributes0, data0,
            attributes1, data1, pairFlags, constantBlock, constantBlockSize);
        if (!PxFilterObjectIsTrigger(attributes0) && !PxFilterObjectIsTrigger(attributes1))
        {
            pairFlags |= PxPairFlag::eNOTIFY_CONTACT_POINTS | PxPairFlag::eNOTIFY_TOUCH_FOUND |
                PxPairFlag::eNOTIFY_TOUCH_PERSISTS | PxPairFlag::eNOTIFY_TOUCH_LOST;
            if ((data0.word3 | data1.word3) & PhysicsWorld::ProjectileFilterFlag)
            {
                pairFlags |= PxPairFlag::ePRE_SOLVER_VELOCITY;
            }
            if ((data0.word3 | data1.word3) & (PhysicsWorld::AimedProjectileFilterFlag | PhysicsWorld::AttachOnContactFilterFlag))
            {
                pairFlags |= PxPairFlag::eDETECT_CCD_CONTACT;
                if (PxGetFilterObjectType(attributes0) == PxFilterObjectType::eARTICULATION ||
                    PxGetFilterObjectType(attributes1) == PxFilterObjectType::eARTICULATION)
                {
                    pairFlags |= PxPairFlag::eNOTIFY_TOUCH_CCD;
                }
            }
            if ((data0.word3 | data1.word3) & PhysicsWorld::AttachOnContactFilterFlag)
            {
                pairFlags |= PxPairFlag::eCONTACT_EVENT_POSE;
            }
        }
        return flags;
    }
}

namespace
{
    class CharacterCapsuleFilter : public PxQueryFilterCallback
    {
    public:
        explicit CharacterCapsuleFilter(const void* owner) : m_Owner(owner)
        {
        }

    public:
        PxQueryHitType::Enum preFilter(const PxFilterData&, const PxShape* shape,
            const PxRigidActor* actor, PxHitFlags&) override
        {
            return actor->userData && actor->userData != m_Owner &&
                shape->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE) &&
                !shape->getFlags().isSet(PxShapeFlag::eTRIGGER_SHAPE) &&
                (shape->getSimulationFilterData().word3 & PhysicsWorld::CharacterImpactTargetFilterFlag)
                ? PxQueryHitType::eTOUCH : PxQueryHitType::eNONE;
        }
        PxQueryHitType::Enum postFilter(const PxFilterData&, const PxQueryHit&,
            const PxShape*, const PxRigidActor*) override
        {
            return PxQueryHitType::eTOUCH;
        }

    private:
        const void* m_Owner;
    };

    class CharacterCapsuleHits : public PxSweepCallback
    {
    public:
        explicit CharacterCapsuleHits(std::vector<PhysicsCapsuleHit>& hits)
            : PxSweepCallback(m_Buffer, 32), m_Hits(hits)
        {
        }

    public:
        PxAgain processTouches(const PxSweepHit* buffer, PxU32 count) override
        {
            for (PxU32 i = 0; i < count; ++i)
            {
                const PxSweepHit& hit = buffer[i];
                if (hit.actor && hit.position.isFinite() && hit.normal.isFinite() && std::isfinite(hit.distance))
                {
                    PhysicsCapsuleHit contact;
                    contact.actor = hit.actor;
                    contact.owner = hit.actor->userData;
                    contact.position = hit.position;
                    contact.normal = hit.normal;
                    contact.distance = hit.distance;
                    m_Hits.push_back(contact);
                }
            }
            return true;
        }

    private:
        std::vector<PhysicsCapsuleHit>& m_Hits;
        PxSweepHit m_Buffer[32];
    };
}

void PhysicsWorld::SweepCharacterCapsule(const PxTransform& pose, float radius, float halfLength,
    const PxVec3& displacement, const void* ignoredOwner, std::vector<PhysicsCapsuleHit>& hits) const
{
    hits.clear();
    if (!m_Scene || !pose.isValid() || !displacement.isFinite() ||
        !std::isfinite(radius) || radius <= 0 || !std::isfinite(halfLength) || halfLength < 0)
    {
        return;
    }
    const float distance = displacement.magnitude();
    const PxVec3 direction = distance > 1e-6f ? displacement / distance : PxVec3(0, 0, 1);
    CharacterCapsuleFilter filter(ignoredOwner);
    CharacterCapsuleHits callback(hits);
    m_Scene->sweep(PxCapsuleGeometry(radius, halfLength), pose, direction, PxMax(distance, 1e-5f), callback,
        PxHitFlag::eDEFAULT | PxHitFlag::eMTD,
        PxQueryFilterData(PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::eNO_BLOCK), &filter);
}

void PhysicsWorld::ContactPair::ReadGroundFriction(const PxContactPair& pair)
{
    groundFriction = {};
    if (points.empty() || !points.front().position.isFinite())
    {
        return;
    }
    // 접촉 보고 버퍼가 유효한 동안 같은 지지면의 마찰 앵커들을 힘과 모멘트로 합친다.
    PxFrictionAnchorStreamIterator anchors(pair.contactPatches, pair.frictionPatches, pair.patchCount);
    while (anchors.hasNextPatch())
    {
        anchors.nextPatch();
        const float normalY = anchors.getNormal().y;
        if (!std::isfinite(normalY) || std::abs(normalY) < MinimumGroundNormalY)
        {
            continue;
        }
        const size_t side = normalY > 0 ? 0 : 1;
        PhysicsGroundFrictionImpulse& friction = groundFriction[side];
        while (anchors.hasNextFrictionAnchor())
        {
            anchors.nextFrictionAnchor();
            const PxVec3& position = anchors.getPosition();
            const PxVec3 impulse = side == 0 ? anchors.getImpulse() : -anchors.getImpulse();
            if (position.isFinite() && impulse.isFinite())
            {
                friction.linear += impulse;
                friction.angular += (position - points.front().position).cross(impulse);
            }
        }
    }
}

void PhysicsWorld::onContact(const PxContactPairHeader& header, const PxContactPair* pairs, PxU32 count)
{
    const PxContactPairVelocity* beforeContact = nullptr;
    const PxContactPairPose* contactPose = nullptr;
    if (header.extraDataStream && header.extraDataStreamSize > 0)
    {
        PxContactPairExtraDataIterator extra(header.extraDataStream, header.extraDataStreamSize);
        if (extra.nextItemSet())
        {
            beforeContact = extra.preSolverVelocity;
            contactPose = extra.eventPose;
        }
    }
    for (PxU32 i = 0; i < count; ++i)
    {
        const physx::PxContactPair& pair = pairs[i];
        std::vector<PhysicsWorld::ContactPair>::iterator cached = std::find_if(m_Contacts.begin(), m_Contacts.end(), [&](const ContactPair& contact) -> bool
            {
            return contact.actors[0] == header.actors[0] && contact.actors[1] == header.actors[1] &&
                contact.shapes[0] == pair.shapes[0] && contact.shapes[1] == pair.shapes[1];
        });
        const bool removed = header.flags.isSet(PxContactPairHeaderFlag::eREMOVED_ACTOR_0) ||
            header.flags.isSet(PxContactPairHeaderFlag::eREMOVED_ACTOR_1) ||
            pair.flags.isSet(PxContactPairFlag::eREMOVED_SHAPE_0) ||
            pair.flags.isSet(PxContactPairFlag::eREMOVED_SHAPE_1);
        if (removed || pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_LOST))
        {
            if (cached != m_Contacts.end())
            {
                m_Contacts.erase(cached);
            }
            continue;
        }
        if (cached == m_Contacts.end())
        {
            m_Contacts.emplace_back();
            cached = m_Contacts.end() - 1;
            for (int side = 0; side < 2; ++side)
            {
                cached->actors[side] = header.actors[side];
                cached->shapes[side] = pair.shapes[side];
            }
        }
        cached->points.resize(pair.contactCount);
        const PxU32 extracted = pair.extractContacts(cached->points.data(), pair.contactCount);
        cached->points.resize(extracted);
        cached->ReadGroundFriction(pair);
        if (cached->clockRevision != m_ClockRevision)
        {
            cached->firstImpulseStep = 0;
        }
        cached->completedStep = m_StepCount + 1;
        cached->clockRevision = m_ClockRevision;
        cached->impactContactId = 0;
        cached->capsuleVelocity = PxVec3(0);
        cached->capsuleApproachVelocity = PxVec3(0);
        cached->capsuleTorqueMultiplier = 0;
        cached->beginsImpact = false;
        for (int side = 0; side < 2; ++side)
        {
            const uint32_t flags = pair.shapes[side]->getSimulationFilterData().word3;
            if ((flags & ProjectileFilterFlag) != 0 && pair.events.isSet(PxPairFlag::eNOTIFY_TOUCH_CCD))
            {
                RecordProjectileCcdImpulses(*header.actors[1 - side], *cached);
            }
            const bool capsule = (flags & CharacterCapsuleFilterFlag) != 0;
            const bool impactSource = capsule || (flags & ProjectileFilterFlag) != 0;
            if (capsule && beforeContact)
            {
                cached->capsuleVelocity = beforeContact->linearVelocity[side];
                // 솔버가 속도를 바꾸기 전에 맞은 강체를 기준으로 캡슐의 진입 방향을 보관한다.
                cached->capsuleApproachVelocity = cached->capsuleVelocity - beforeContact->linearVelocity[1 - side];
            }
            // 같은 형상 쌍에서 처음으로 솔버 충격량이 생긴 스텝을 기록한다.
            if (impactSource && cached->firstImpulseStep == 0 &&
                std::any_of(cached->points.begin(), cached->points.end(), [](const PxContactPairPoint& point) -> bool
                {
                    return point.impulse.magnitudeSquared() > 1e-8f;
                }))
            {
                cached->firstImpulseStep = cached->completedStep;
            }
            if (impactSource)
            {
                RecordImpactContact(*cached, side, capsule, beforeContact);
            }
            if (flags & AttachOnContactFilterFlag)
            {
                PxRigidDynamic* projectile = header.actors[side]->is<PxRigidDynamic>();
                const PxRigidActor* target = header.actors[1 - side]->is<PxRigidActor>();
                if (projectile && target)
                {
                    RecordProjectileAttachment(*projectile, *target, *cached, side, beforeContact, contactPose);
                }
            }
            if (!(flags & AimedProjectileFilterFlag))
            {
                continue;
            }
            PxRigidDynamic* ball = header.actors[side]->is<PxRigidDynamic>();
            if (ball && ball->getActorFlags().isSet(PxActorFlag::eDISABLE_GRAVITY) &&
                std::any_of(cached->points.begin(), cached->points.end(), [](const PxContactPairPoint& point) -> bool
                {
                    return point.separation <= 0 || point.impulse.magnitudeSquared() > 0;
                }))
            {
                m_ImpactedAimedProjectiles.push_back(ball);
            }
        }
    }
    // 잠든 바디에는 PERSISTS가 오지 않으므로 LOST 또는 명시적인 무효화 전까지 보존한다.
}

void PhysicsWorld::RecordProjectileCcdImpulses(PxActor& target, const ContactPair& pair)
{
    PxArticulationLink* link = target.is<PxArticulationLink>();
    if (!link)
    {
        return;
    }
    for (const PxContactPairPoint& point : pair.points)
    {
        if (point.position.isFinite() && point.impulse.isFinite() && !point.impulse.isZero())
        {
            const PxVec3 impulse = pair.actors[0] == link ? point.impulse : -point.impulse;
            m_ProjectileCcdImpulses.push_back({link, point.position, impulse});
        }
    }
}

void PhysicsWorld::ApplyProjectileCcdImpulses()
{
    for (const ProjectileCcdImpulse& hit : m_ProjectileCcdImpulses)
    {
        PxArticulationLink& link = *hit.link;
        PxArticulationReducedCoordinate& rig = link.getArticulation();
        if (!link.getInboundJoint())
        {
            // 스윕 CCD가 솔버 실행 뒤 루트에 직접 더한 속도만 되돌린다.
            const PxVec3 rootVelocity = rig.getArticulationFlags().isSet(PxArticulationFlag::eFIX_BASE)
                ? PxVec3(0) : rig.getRootLinearVelocity() - hit.impulse * link.getInvMass();
            rig.setRootLinearVelocity(rootVelocity);
        }
        // 루트와 관절 속도로 링크들을 동기화하고, 다음 고정 스텝에서 실측 충격량을 접촉점에 한 번 전달한다.
        rig.updateKinematic(PxArticulationKinematicFlag::eVELOCITY);
        PxRigidBodyExt::addForceAtPos(link, hit.impulse / static_cast<float>(FixedDeltaTime), hit.position, PxForceMode::eFORCE);
    }
    m_ProjectileCcdImpulses.clear();
}

void PhysicsWorld::RecordProjectileAttachment(PxRigidDynamic& projectile, const PxRigidActor& target, const ContactPair& pair,
    int side, const PxContactPairVelocity* velocity, const PxContactPairPose* pose)
{
    std::vector<StoppedProjectile>::iterator entry = std::find_if(m_StoppedProjectiles.begin(), m_StoppedProjectiles.end(),
        [&projectile](const StoppedProjectile& stopped) -> bool
        {
            return stopped.actor == &projectile;
        });
    if (entry != m_StoppedProjectiles.end() && entry->step != pair.completedStep)
    {
        return;
    }
    for (const PxContactPairPoint& point : pair.points)
    {
        const float weight = point.impulse.magnitudeSquared();
        if (!point.position.isFinite() || !std::isfinite(weight) || (weight == 0 && point.separation > 0) ||
            (entry != m_StoppedProjectiles.end() && weight <= entry->weight))
        {
            continue;
        }
        PxVec3 direction = velocity ? velocity->linearVelocity[side] : PxVec3(0);
        if (!direction.isFinite() || direction.normalize() < 1e-5f)
        {
            direction = side == 0 ? -point.normal : point.normal;
        }
        const PxTransform targetPose = pose ? pose->globalPose[1 - side] : target.getGlobalPose();
        if (!direction.isNormalized() || !targetPose.isValid())
        {
            continue;
        }
        if (entry == m_StoppedProjectiles.end())
        {
            m_StoppedProjectiles.emplace_back();
            entry = m_StoppedProjectiles.end() - 1;
            entry->actor = &projectile;
            entry->step = pair.completedStep;
        }
        entry->weight = weight;
        entry->attachment.target = &target;
        entry->attachment.targetOwner = target.userData;
        entry->attachment.targetName = target.getName() ? target.getName() : "";
        const PxTransform contact(point.position, PxShortestRotation(PxVec3(1, 0, 0), direction));
        entry->attachment.localPose = targetPose.transformInv(contact);
    }
}

const PhysicsProjectileAttachment* PhysicsWorld::GetProjectileAttachment(const PxRigidDynamic& projectile) const
{
    for (const StoppedProjectile& entry : m_StoppedProjectiles)
    {
        if (entry.actor == &projectile)
        {
            return &entry.attachment;
        }
    }
    return nullptr;
}

bool PhysicsWorld::SetProjectileBodyImpulse(const PxRigidDynamic& projectile, float bodyMagnitude,
    float torqueMultiplier, float partMagnitude)
{
    return SetImpactImpulseSettings(projectile, {partMagnitude, bodyMagnitude, torqueMultiplier});
}

bool PhysicsWorld::SetImpactImpulseSettings(const PxRigidDynamic& source, const ImpactImpulseSettings& settings)
{
    if (!m_Scene || source.getScene() != m_Scene || !settings.IsValid())
    {
        return false;
    }
    std::vector<ImpactSource>::iterator entry = std::find_if(m_ImpactSources.begin(), m_ImpactSources.end(),
        [&source](const ImpactSource& candidate) -> bool
        {
            return candidate.actor == &source;
        });
    if (entry == m_ImpactSources.end())
    {
        m_ImpactSources.emplace_back();
        entry = m_ImpactSources.end() - 1;
        entry->actor = &source;
    }
    entry->settings = settings;
    return true;
}

void PhysicsWorld::RecordGroundedImpactReceiver(const void* owner)
{
    if (owner && std::find(m_GroundedImpactReceivers.begin(), m_GroundedImpactReceivers.end(), owner) == m_GroundedImpactReceivers.end())
    {
        m_GroundedImpactReceivers.push_back(owner);
    }
}

void PhysicsWorld::RecordImpactContact(ContactPair& pair, int sourceSide, bool capsule, const PxContactPairVelocity* beforeContact)
{
    const PxActor* source = pair.actors[sourceSide];
    const PxActor* target = pair.actors[1 - sourceSide];
    if (!target->is<PxRigidBody>() || (pair.shapes[1 - sourceSide]->getSimulationFilterData().word3 & ProjectileFilterFlag))
    {
        return;
    }
    // 캐릭터는 소유자로 묶어 접촉 본이나 물리 모드가 바뀌어도 한 번만 적용한다.
    const void* sourceKey = capsule && source->userData ? source->userData : static_cast<const void*>(source);
    const void* receiver = target->userData;
    if (!receiver)
    {
        const PxArticulationLink* link = target->is<PxArticulationLink>();
        receiver = link ? static_cast<const void*>(&link->getArticulation()) : static_cast<const void*>(target);
    }
    std::vector<ImpactContact>::iterator contact = std::find_if(m_ImpactContacts.begin(), m_ImpactContacts.end(),
        [sourceKey, receiver](const ImpactContact& entry) -> bool
        {
            return entry.source == sourceKey && entry.receiver == receiver;
        });
    const bool firstImpulse = pair.firstImpulseStep == pair.completedStep;
    if (contact == m_ImpactContacts.end() || (contact->firstImpulseStep == 0 && firstImpulse))
    {
        const std::vector<ImpactSource>::const_iterator registered = std::find_if(m_ImpactSources.begin(), m_ImpactSources.end(),
            [source](const ImpactSource& entry) -> bool
            {
                return entry.actor == source;
            });
        if (registered == m_ImpactSources.end())
        {
            return;
        }
        if (contact == m_ImpactContacts.end())
        {
            m_ImpactContacts.emplace_back();
            contact = m_ImpactContacts.end() - 1;
            contact->source = sourceKey;
            contact->receiver = receiver;
            contact->id = m_NextImpactContactId++;
        }
        // 접촉 여유 거리에서 먼저 보고된 형상도 실제 충격량이 생긴 시점의 설정을 쓴다.
        if (firstImpulse)
        {
            contact->firstImpulseStep = pair.completedStep;
            contact->settings = registered->settings;
            contact->fromCharacterCapsule = capsule;
            const PxU32 flags = pair.shapes[sourceSide]->getSimulationFilterData().word3;
            const bool arrow = (flags & ProjectileFilterFlag) != 0 && (flags & AttachOnContactFilterFlag) != 0;
            contact->groundedArrowHit = arrow && std::find(m_GroundedImpactReceivers.begin(),
                m_GroundedImpactReceivers.end(), receiver) != m_GroundedImpactReceivers.end();
        }
    }
    pair.impactContactId = contact->id;
    pair.capsuleTorqueMultiplier = capsule ? contact->settings.torqueMultiplier : 0.0f;
    if (contact->firstImpulseStep != pair.completedStep)
    {
        return;
    }
    pair.beginsImpact = true;
    if (contact->settings.bodyImpulse == 0 && contact->settings.partImpulse == 0 &&
        !(capsule && contact->settings.torqueMultiplier > 0))
    {
        return;
    }
    if (!capsule && beforeContact && contact->incomingDirection.isZero())
    {
        const PxVec3 incoming = beforeContact->linearVelocity[sourceSide];
        if (incoming.isFinite() && incoming.magnitudeSquared() > 1e-8f)
        {
            contact->incomingDirection = incoming.getNormalized();
        }
    }
    // 월드 좌표가 커도 정밀도를 유지하도록 첫 접촉점 기준으로 작용점과 각충격량을 합산한다.
    for (const PxContactPairPoint& point : pair.points)
    {
        const float weight = point.impulse.magnitude();
        if (point.position.isFinite() && std::isfinite(weight) && weight > 0)
        {
            if (contact->weight == 0)
            {
                contact->firstPosition = point.position;
            }
            const PxVec3 offset = point.position - contact->firstPosition;
            const PxVec3 impulse = sourceSide == 0 ? -point.impulse : point.impulse;
            contact->weight += weight;
            contact->weightedOffset += offset * weight;
            contact->contactImpulse += impulse;
            contact->contactMoment += offset.cross(impulse);
        }
    }
}

bool PhysicsWorld::GetImpactResponse(uint64_t id, PhysicsImpactResponse& response) const
{
    for (const ImpactContact& contact : m_ImpactContacts)
    {
        if (contact.id == id && contact.firstImpulseStep == m_StepCount && !contact.consumed)
        {
            if (contact.weight <= 0 || !std::isfinite(contact.weight))
            {
                return false;
            }
            const PxVec3 direction = contact.incomingDirection.isZero() ? contact.contactImpulse.getNormalized() : contact.incomingDirection;
            const PxVec3 offset = contact.weightedOffset / contact.weight;
            response.position = contact.firstPosition + offset;
            response.impulse = direction * contact.settings.bodyImpulse;
            response.partImpulse = direction * contact.settings.partImpulse;
            response.contactImpulse = contact.contactImpulse;
            response.contactMomentAtPosition = contact.contactMoment - offset.cross(contact.contactImpulse);
            response.torqueMultiplier = contact.settings.torqueMultiplier;
            response.groundedArrowHit = contact.groundedArrowHit;
            response.fromCharacterCapsule = contact.fromCharacterCapsule;
            return response.position.isFinite() && response.impulse.isFinite() && response.partImpulse.isFinite() &&
                response.contactImpulse.isFinite() && response.contactMomentAtPosition.isFinite() &&
                (!response.impulse.isZero() || !response.partImpulse.isZero() ||
                    (response.fromCharacterCapsule && response.torqueMultiplier > 0));
        }
    }
    return false;
}

bool PhysicsWorld::ConsumeImpactContact(uint64_t id)
{
    for (ImpactContact& contact : m_ImpactContacts)
    {
        if (contact.id == id && contact.firstImpulseStep == m_StepCount && !contact.consumed)
        {
            contact.consumed = true;
            return true;
        }
    }
    return false;
}

void PhysicsWorld::InvalidateContacts(const PxRigidActor& body)
{
    m_Contacts.erase(std::remove_if(m_Contacts.begin(), m_Contacts.end(), [&](const ContactPair& pair) -> bool
                         {
        return pair.actors[0] == &body || pair.actors[1] == &body;
    }),
        m_Contacts.end());
}

void PhysicsWorld::GetCharacterCapsuleContacts(const PxRigidActor& body,
    std::vector<PhysicsCapsuleContact>& contacts) const
{
    contacts.clear();
    if (!m_Scene || body.getScene() != m_Scene)
    {
        return;
    }
    for (const ContactPair& pair : m_Contacts)
    {
        const int side = pair.actors[0] == &body ? 0 : pair.actors[1] == &body ? 1 : -1;
        if (side < 0 || pair.completedStep != m_StepCount || pair.clockRevision != m_ClockRevision ||
            !(pair.shapes[side]->getSimulationFilterData().word3 & CharacterCapsuleFilterFlag))
        {
            continue;
        }
        const PxRigidActor* other = pair.actors[1 - side]->is<PxRigidActor>();
        if (!other || pair.points.empty())
        {
            continue;
        }
        PhysicsCapsuleContact contact;
        contact.actor = other;
        contact.owner = other->userData;
        for (const PxContactPairPoint& point : pair.points)
        {
            contact.position += point.position;
            contact.impulse += side == 0 ? -point.impulse : point.impulse;
            contact.normal += side == 0 ? -point.normal : point.normal;
            contact.normalImpulse += PxMax(0.0f, point.impulse.dot(point.normal));
        }
        contact.position /= static_cast<float>(pair.points.size());
        contact.normal.normalize();
        contacts.push_back(contact);
    }
}

void PhysicsWorld::onRelease(const PxBase* object, void*, PxDeletionEventFlag::Enum)
{
    for (StoppedProjectile& entry : m_StoppedProjectiles)
    {
        if (entry.attachment.target == object)
        {
            entry.attachment.target = nullptr;
        }
    }
    m_StoppedProjectiles.erase(std::remove_if(m_StoppedProjectiles.begin(), m_StoppedProjectiles.end(),
        [object](const StoppedProjectile& entry) -> bool
        {
            return entry.actor == object;
        }), m_StoppedProjectiles.end());
    // 해제된 객체를 역참조하지 않는다. PA 재생성 시 같은 주소가 재사용돼도 접촉이 남지 않는다.
    m_ImpactSources.erase(std::remove_if(m_ImpactSources.begin(), m_ImpactSources.end(),
        [object](const ImpactSource& settings) -> bool
        {
            return settings.actor == object;
        }), m_ImpactSources.end());
    m_ImpactContacts.erase(std::remove_if(m_ImpactContacts.begin(), m_ImpactContacts.end(),
        [object](const ImpactContact& contact) -> bool
        {
            return contact.source == object || contact.receiver == object;
        }), m_ImpactContacts.end());
    m_Contacts.erase(std::remove_if(m_Contacts.begin(), m_Contacts.end(), [&](const ContactPair& pair) -> bool
                         {
        return pair.actors[0] == object || pair.actors[1] == object ||
            pair.shapes[0] == object || pair.shapes[1] == object;
    }),
        m_Contacts.end());
}

bool PhysicsWorld::HasContact(const PxRigidActor& first, const PxRigidActor& second) const
{
    if (!m_Scene || &first == &second || first.getScene() != m_Scene || second.getScene() != m_Scene)
    {
        return false;
    }
    for (const ContactPair& pair : m_Contacts)
    {
        const bool matches = (pair.actors[0] == &first && pair.actors[1] == &second) ||
            (pair.actors[0] == &second && pair.actors[1] == &first);
        if (!matches || pair.clockRevision != m_ClockRevision ||
            !pair.shapes[0]->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE) ||
            !pair.shapes[1]->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE))
        {
            continue;
        }
        for (const PxContactPairPoint& point : pair.points)
        {
            // 접촉 오프셋 안에 들어온 근접 상태만으로는 닿았다고 표시하지 않는다.
            if (point.position.isFinite() && point.normal.isFinite() && point.impulse.isFinite() &&
                std::isfinite(point.separation) && (point.separation <= 0 || point.impulse.dot(point.normal) > 0))
            {
                return true;
            }
        }
    }
    return false;
}

bool PhysicsWorld::GetGroundContact(const PxRigidActor& body, PhysicsGroundContact& contact,
    const void* ignoredOwner) const
{
    contact = {};
    if (!m_Scene || body.getScene() != m_Scene)
    {
        return false;
    }
    const PxVec3 bodyPosition = body.getGlobalPose().p;
    for (const PhysicsWorld::ContactPair& pair : m_Contacts)
    {
        const int side = pair.actors[0] == &body ? 0 : pair.actors[1] == &body ? 1 : -1;
        if (side < 0)
        {
            continue;
        }
        const physx::PxActor* other = pair.actors[1 - side];
        if (other->getScene() != m_Scene || (ignoredOwner && other->userData == ignoredOwner) ||
            !pair.shapes[0]->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE) ||
            !pair.shapes[1]->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE))
        {
            continue;
        }
        const physx::PxArticulationLink* link = body.is<PxArticulationLink>();
        const physx::PxArticulationLink* otherLink = other->is<PxArticulationLink>();
        if (link && otherLink && &link->getArticulation() == &otherLink->getArticulation())
        {
            continue;
        }
        const uint32_t previousPointCount = contact.pointCount;
        for (const physx::PxContactPairPoint& point : pair.points)
        {
            const PxVec3 normal = side == 0 ? point.normal : -point.normal;
            // 이동 캡슐과 같은 45도 기준으로 벽을 제외한다. 접촉 오프셋 안의 근접만으로는 지지가 아니다.
            if (point.position.isFinite() && normal.isFinite() && normal.y >= MinimumGroundNormalY &&
                (point.separation <= 0 || point.impulse.dot(point.normal) > 0))
            {
                contact.position += point.position;
                contact.normal += normal;
                ++contact.pointCount;
                contact.normalImpulse += physx::PxMax(0.0f, point.impulse.dot(point.normal));
            }
        }
        if (contact.pointCount > previousPointCount && pair.completedStep == m_StepCount &&
            pair.clockRevision == m_ClockRevision && pair.points.front().position.isFinite())
        {
            const PhysicsGroundFrictionImpulse& friction = pair.groundFriction[side];
            contact.friction.linear += friction.linear;
            contact.friction.angular += friction.angular + (pair.points.front().position - bodyPosition).cross(friction.linear);
        }
    }
    if (contact.pointCount == 0)
    {
        return false;
    }
    contact.position /= float(contact.pointCount);
    contact.normal.normalize();
    contact.friction.angular -= (contact.position - bodyPosition).cross(contact.friction.linear);
    return true;
}

float PhysicsWorld::GetExternalImpactImpulse(const PxRigidActor& body, const void* ignoredOwner,
    std::vector<PhysicsContactImpulse>* contacts) const
{
    float impulse = 0;
    if (contacts)
    {
        contacts->clear();
    }
    if (!m_Scene || body.getScene() != m_Scene)
    {
        return impulse;
    }
    for (const PhysicsWorld::ContactPair& pair : m_Contacts)
    {
        const int side = pair.actors[0] == &body ? 0 : pair.actors[1] == &body ? 1 : -1;
        // 잠든 접촉의 과거 충격량을 매 프레임 새 충격처럼 재사용하지 않는다.
        if (side < 0 || pair.completedStep != m_StepCount || pair.clockRevision != m_ClockRevision)
        {
            continue;
        }
        const physx::PxActor* other = pair.actors[1 - side];
        const physx::PxArticulationLink* link = body.is<PxArticulationLink>();
        const physx::PxArticulationLink* otherLink = other->is<PxArticulationLink>();
        if (other->getScene() != m_Scene || (ignoredOwner && other->userData == ignoredOwner) ||
            (link && otherLink && &link->getArticulation() == &otherLink->getArticulation()) ||
            !pair.shapes[0]->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE) ||
            !pair.shapes[1]->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE))
        {
            continue;
        }
        const PxFilterData sourceData = pair.shapes[1 - side]->getSimulationFilterData();
        const PxU32 sourceFlags = sourceData.word3;
        const bool projectile = (sourceFlags & ProjectileFilterFlag) != 0;
        const bool capsule = (sourceFlags & CharacterCapsuleFilterFlag) != 0;
        for (const physx::PxContactPairPoint& point : pair.points)
        {
            const PxVec3 normal = side == 0 ? point.normal : -point.normal;
            if (normal.isFinite() && (projectile || (capsule && pair.beginsImpact) || normal.y < .70710678f) && point.impulse.isFinite())
            {
                impulse += point.impulse.magnitude();
                if (contacts && point.position.isFinite())
                {
                    PhysicsContactImpulse contact;
                    contact.impactContactId = projectile || capsule ? pair.impactContactId : 0;
                    contact.position = point.position;
                    contact.impulse = side == 0 ? point.impulse : -point.impulse;
                    contact.outwardNormal = -normal;
                    contact.fromProjectile = projectile;
                    contact.newProjectileHit = projectile && (pair.impactContactId != 0 ? pair.beginsImpact : pair.firstImpulseStep == m_StepCount);
                    contact.fromCharacterCapsule = capsule;
                    contact.newCapsuleHit = capsule && pair.beginsImpact;
                    contact.fromAnimatedCapsule = (sourceFlags & AnimatedCapsuleFilterFlag) != 0;
                    contact.capsuleVelocity = pair.capsuleVelocity;
                    contact.capsuleApproachVelocity = pair.capsuleApproachVelocity;
                    contact.capsuleGroup = sourceData.word2;
                    contact.capsuleTorqueMultiplier = pair.capsuleTorqueMultiplier;
                    contacts->push_back(contact);
                }
            }
        }
    }
    return impulse;
}

bool PhysicsWorld::HasApproachingImpact(const PxRigidBody& body, float totalMass, float minimumDeltaVelocity,
    const void* ignoredOwner, float deferCapsuleDeltaVelocity) const
{
    if (!m_Scene || body.getScene() != m_Scene || !std::isfinite(totalMass) || totalMass <= 0 ||
        !std::isfinite(minimumDeltaVelocity) || minimumDeltaVelocity <= 0)
    {
        return false;
    }
    std::vector<PxActor*> actors(m_Scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC));
    m_Scene->getActors(PxActorTypeFlag::eRIGID_DYNAMIC, actors.data(), static_cast<PxU32>(actors.size()));
    std::vector<PxShape*> targetShapes(body.getNbShapes());
    body.getShapes(targetShapes.data(), static_cast<PxU32>(targetShapes.size()));
    for (PxActor* actor : actors)
    {
        PxRigidDynamic* source = actor->is<PxRigidDynamic>();
        if (!source || source == &body || (ignoredOwner && source->userData == ignoredOwner) ||
            source->getRigidBodyFlags().isSet(PxRigidBodyFlag::eKINEMATIC))
        {
            continue;
        }
        const PxVec3 velocity = source->getLinearVelocity() - body.getLinearVelocity();
        const float speed = velocity.magnitude();
        const float massRatio = source->getMass() / (source->getMass() + totalMass);
        if (!velocity.isFinite() || speed * massRatio < minimumDeltaVelocity || speed < 1e-6f)
        {
            continue;
        }
        std::vector<PxShape*> sourceShapes(source->getNbShapes());
        source->getShapes(sourceShapes.data(), static_cast<PxU32>(sourceShapes.size()));
        for (const PxShape* sourceShape : sourceShapes)
        {
            if (!sourceShape->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE))
            {
                continue;
            }
            for (const PxShape* targetShape : targetShapes)
            {
                if (!targetShape->getFlags().isSet(PxShapeFlag::eSIMULATION_SHAPE))
                {
                    continue;
                }
                PxPairFlags pairFlags;
                const PxFilterFlags filter = ContactFilter(PxFilterObjectType::eRIGID_DYNAMIC, sourceShape->getSimulationFilterData(),
                    PxFilterObjectType::eRIGID_DYNAMIC | PxFilterObjectFlag::eKINEMATIC, targetShape->getSimulationFilterData(),
                    pairFlags, nullptr, 0);
                if (filter.isSet(PxFilterFlag::eSUPPRESS) || filter.isSet(PxFilterFlag::eKILL))
                {
                    continue;
                }
                PxSweepHit hit;
                const bool collision = PxGeometryQuery::sweep(velocity / speed, speed * static_cast<float>(FixedDeltaTime),
                    sourceShape->getGeometry(), source->getGlobalPose() * sourceShape->getLocalPose(),
                    targetShape->getGeometry(), body.getGlobalPose() * targetShape->getLocalPose(), hit,
                    PxHitFlag::eDEFAULT, sourceShape->getContactOffset() + targetShape->getContactOffset());
                if (!collision)
                {
                    continue;
                }
                const float deltaVelocity = -velocity.dot(hit.normal) * massRatio;
                const bool capsule = (sourceShape->getSimulationFilterData().word3 & CharacterCapsuleFilterFlag) != 0;
                if (deltaVelocity >= minimumDeltaVelocity && !(capsule && deltaVelocity >= deferCapsuleDeltaVelocity))
                {
                    return true;
                }
            }
        }
    }
    return false;
}

void PhysicsWorld::onConstraintBreak(PxConstraintInfo*, PxU32)
{
}

void PhysicsWorld::onWake(PxActor**, PxU32)
{
}

void PhysicsWorld::onSleep(PxActor**, PxU32)
{
}

void PhysicsWorld::onTrigger(PxTriggerPair*, PxU32)
{
}

void PhysicsWorld::onAdvance(const PxRigidBody* const*, const PxTransform*, PxU32)
{
}

void PhysicsWorld::ErrorCallback::reportError(PxErrorCode::Enum code, const char* message,
    const char* file, int line)
{
    if (code != PxErrorCode::eDEBUG_INFO && code != PxErrorCode::eDEBUG_WARNING)
    {
        ++errors;
    }
    PxDefaultErrorCallback::reportError(code, message, file, line);
}

PhysicsWorld::~PhysicsWorld()
{
    Shutdown();
}

bool PhysicsWorld::SupportsPvd()
{
    // 저장소에 포함된 SDK 설정에 맞춘다. Release에서는 PVD 계측을 사용하지 않는다.
#if defined(_DEBUG) || defined(PROFILE)
    return true;
#else
    return false;
#endif
}

bool PhysicsWorld::Initialize(bool connectPvd)
{
    if (IsInitialized())
    {
        return true;
    }

    m_ErrorCallback.errors = 0;
    m_Foundation = PxCreateFoundation(PX_PHYSICS_VERSION, m_Allocator, m_ErrorCallback);
    if (!m_Foundation)
    {
        return false;
    }

    if (SupportsPvd())
    {
        m_Pvd = PxCreatePvd(*m_Foundation);
        m_Transport = PxDefaultPvdSocketTransportCreate("127.0.0.1", 5425, 100);
        if (connectPvd)
        {
            ConnectPvd(); // 디버거가 없어도 시뮬레이션은 실행할 수 있어야 한다.
        }
    }

    m_Physics = PxCreatePhysics(PX_PHYSICS_VERSION, *m_Foundation,
        PxTolerancesScale(), true, m_Pvd);
    if (m_Physics)
    {
        m_ExtensionsInitialized = PxInitExtensions(*m_Physics, m_Pvd);
    }
    if (!m_Physics || !m_ExtensionsInitialized)
    {
        Shutdown();
        return false;
    }

    // 물리 코어 수가 아니라, Windows가 보고하는 논리 프로세서 수를 조회한다.
    SYSTEM_INFO systemInfo{};
    GetSystemInfo(&systemInfo);
    const uint32_t logicalProcessorCount = systemInfo.dwNumberOfProcessors;

    // 레퍼런스처럼 메인 스레드의 작업 여유를 고려해 PhysX 워커를 하나 적게 만든다.
    // 예: 8코어 / 16논리 프로세서 CPU라면 워커 15개. 특정 코어를 전용으로 예약하는 것은 아니다.
    // 논리 프로세서가 1개이거나 조회값이 0이어도 최소 1개를 유지하고, unsigned 뺄셈 언더플로를 막는다.
    const uint32_t workerCount = logicalProcessorCount > 1 ? logicalProcessorCount - 1 : 1;

    // 이 디스패처가 PhysX 내부 작업을 워커에 분배한다. 아래에서 Scene의 cpuDispatcher로 연결한다.
    m_Dispatcher = PxDefaultCpuDispatcherCreate(workerCount);
    m_Material = m_Physics->createMaterial(0.6f, 0.5f, 0.1f);
    if (!m_Dispatcher || !m_Material)
    {
        Shutdown();
        return false;
    }

    return CreateScene();
}

bool PhysicsWorld::InitializeScene(PhysicsWorld& owner)
{
    if (this == &owner || !owner.IsInitialized() || IsInitialized())
    {
        return false;
    }
    m_ServiceOwner = &owner;
    m_Physics = owner.m_Physics;
    m_Dispatcher = owner.m_Dispatcher;
    m_Material = owner.m_Material;
    return CreateScene();
}

bool PhysicsWorld::CreateScene()
{
    PxSceneDesc desc(m_Physics->getTolerancesScale());
    desc.solverType = PxSolverType::eTGS;
    // 중력/관절 보상력을 각 TGS 반복에 나눠 적용해 드라이브의 정상 상태 속도 편향을 줄인다.
    desc.flags |= PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS;
    // 조준 공은 두꺼운 표적에서도 1cm 이상 진행하면 쓸어 지나간 구간을 검사한다.
    desc.flags |= PxSceneFlag::eENABLE_CCD;
    desc.ccdThreshold = .01f;
    desc.gravity = PxVec3(0.0f, -9.81f, 0.0f);
    desc.cpuDispatcher = m_Dispatcher;
    desc.filterShader = ContactFilter;
    desc.simulationEventCallback = this;
    m_Scene = m_Physics->createScene(desc);
    if (!m_Scene)
    {
        Shutdown();
        return false;
    }
    m_Physics->registerDeletionListener(*this, PxDeletionEventFlag::eUSER_RELEASE | PxDeletionEventFlag::eMEMORY_RELEASE);
    m_ListeningForDeletion = true;
    if (PxPvdSceneClient* client = m_Scene->getScenePvdClient())
    {
        client->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONSTRAINTS, true);
        client->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_CONTACTS, true);
        // 이동 쿼리를 전송하면 스윕한 캡슐 영역이 PA 위에 겹쳐 표시되므로 제외한다.
        client->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_SCENEQUERIES, false);
    }
    ResetClock();
    return true;
}

void PhysicsWorld::Shutdown()
{
    m_QueryCapsules.clear();
    if (m_ListeningForDeletion)
    {
        m_Physics->unregisterDeletionListener(*this);
        m_ListeningForDeletion = false;
    }
    m_Contacts.clear();
    m_ImpactSources.clear();
    m_StoppedProjectiles.clear();
    m_ProjectileCcdImpulses.clear();
    Release(m_Scene); // Actor와 각 Actor가 독점 소유하는 형상도 함께 해제한다.
    if (m_ServiceOwner)
    {
        m_Physics = nullptr;
        m_Dispatcher = nullptr;
        m_Material = nullptr;
        m_ServiceOwner = nullptr;
        ResetClock();
        return;
    }
    Release(m_Material);
    Release(m_Dispatcher);
    if (m_ExtensionsInitialized)
    {
        PxCloseExtensions();
        m_ExtensionsInitialized = false;
    }
    Release(m_Physics);
    Release(m_Pvd);
    Release(m_Transport);
    Release(m_Foundation);
    ResetClock();
}

bool PhysicsWorld::ConnectPvd(bool reconnect)
{
    if (!m_Pvd || !m_Transport)
    {
        return false;
    }
    if (!reconnect && IsPvdConnected())
    {
        return true;
    }
    m_Pvd->disconnect();
    if (!m_Pvd->connect(*m_Transport, PxPvdInstrumentationFlag::eALL))
    {
        return false;
    }
    // 데모가 Start drop 입력을 기다리는 동안에도 초기 씬 데이터를 전달한다.
    m_Transport->lock().flush();
    m_Transport->unlock();
    return IsPvdConnected();
}

bool PhysicsWorld::IsPvdConnected() const
{
    // 소켓 상태는 입출력 시 갱신된다. 일시정지 중에는 쓰기가 없어 디버거 종료를
    // 감지하지 못할 수 있으므로, 명시적 재연결로 이 경우도 처리한다.
    return m_Pvd && m_Pvd->isConnected(false);
}

void PhysicsWorld::ResetClock()
{
    ++m_ClockRevision;
    m_ImpactContacts.clear();
    m_Accumulator = 0.0;
    m_DroppedTime = 0.0;
    m_StepCount = 0;
    m_LastSubsteps = 0;
}

void PhysicsWorld::Step(const BeforeStep& beforeStep)
{
    if (!m_Scene)
    {
        return;
    }

    // 콜백함수
    // 이 부분에서 물리 시뮬레이션 전에 전달 받은 콜백을 호출한다. 콜백은 물리 시뮬레이션 전에 Actor의 pose를 읽어서, 물리 시뮬레이션에 반영할 목표 자세를 갱신하는데 사용된다.
    // 콜백을 사용한 이유는 다음과같다.
    // world만 actor를 소유하고 불필요한 참조를 만들지 않기 위해서다. physicsworld는 그냥 단순하게 물리만 계산하고 actor의 소유는 world가 담당하게하기 위해서다.
    // World -> 어떤 액터를 어떻게 갱신할지 결정해서 콜백으로 전달
    // PhysicWorld -> 물리 스텝 직전에 콜백을 실행하고 PhysX 계산진행
    // 여기서 줄이는건 PhysicWorld가 World나 Actor의 내부 구조를 알아야 하는 의존성을 줄이기 위해서다. 콜백을 전달해도 액터의 소유권이나 관리책임은 그대로 World가 담당한다.
    m_GroundedImpactReceivers.clear();
    if (beforeStep)
    {
        beforeStep(static_cast<float>(FixedDeltaTime));
    }

    // 캐릭터가 직전 접촉의 충격과 피격 반응을 읽은 뒤, 다음 솔버부터 꽂힌 발사체를 제외한다.
    for (const StoppedProjectile& stopped : m_StoppedProjectiles)
    {
        if (!stopped.actor->getActorFlags().isSet(PxActorFlag::eDISABLE_SIMULATION))
        {
            PxShape* shape = nullptr;
            if (stopped.actor->getShapes(&shape, 1) == 1)
            {
                shape->setFlag(PxShapeFlag::eSCENE_QUERY_SHAPE, false);
            }
            stopped.actor->setActorFlag(PxActorFlag::eDISABLE_SIMULATION, true);
        }
    }

    if (IsPvdConnected())
    {
        std::vector<PxDebugLine> lines;
        GetCapsuleDebugLines(lines);
        if (!lines.empty())
        {
            m_Scene->getScenePvdClient()->drawLines(lines.data(), static_cast<PxU32>(lines.size()));
        }
    }

    // 이 부분에서 PhsyX를 생성할때 할당 처리한 워커스레드를 이용해서 물리 시뮬레이션을 진행한다. FixedDeltaTime은 1/60초로 고정되어 있다.
    {
        FramePerformance::Scope physicsTiming(FramePerformance::Category::PhysXStep);
        m_Scene->simulate(static_cast<float>(FixedDeltaTime));

        // PhysX는 시뮬레이션이 끝나면 fetchResults()를 호출해야 한다. fetchResults()가 끝나야 Actor의 pose를 읽을 수 있다. true파라미터는 simulate의 결과를 다 받고 진행하겠다는 뜻.
        m_Scene->fetchResults(true);
    }
    ApplyProjectileCcdImpulses();
    // 모든 형상의 접촉 보고가 끝나야 캐릭터 단위로 접촉이 끊겼는지 알 수 있다.
    m_ImpactContacts.erase(std::remove_if(m_ImpactContacts.begin(), m_ImpactContacts.end(),
        [this](const ImpactContact& contact) -> bool
        {
            return std::none_of(m_Contacts.begin(), m_Contacts.end(), [&contact](const ContactPair& pair) -> bool
            {
                return pair.impactContactId == contact.id;
            });
        }), m_ImpactContacts.end());
    // 접촉 콜백에서는 PhysX 바디를 수정할 수 없으므로 다음 고정 스텝 전에 적용한다.
    for (PxRigidDynamic* ball : m_ImpactedAimedProjectiles)
    {
        ball->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, false);
    }
    m_ImpactedAimedProjectiles.clear();
    ++m_StepCount;
    m_LastSubsteps = 1;
}

/*
이번 프레임에 지난 시간을 받아서 물리 시뮬레이션을 몇 번 실행할지 결정한다

*/
uint32_t PhysicsWorld::Update(double elapsedSeconds, const BeforeStep& beforeStep)
{
    m_LastSubsteps = 0;
    if (!m_Scene || !std::isfinite(elapsedSeconds) || elapsedSeconds <= 0.0)
    {
        return 0;
    }

    // 현재 프레임에서는 최대 8스텝만 반영한다. 디버거나 창 조작으로 오래 멈춘 시간은 버려
    // 미처리 시간이 계속 쌓이지 않게 하되, 이전의 고정 스텝 미만 누적 시간은 보존한다.
    const double maxElapsed = FixedDeltaTime * MaxSubsteps;
    if (elapsedSeconds > maxElapsed)
    {
        m_DroppedTime += elapsedSeconds - maxElapsed;
        elapsedSeconds = maxElapsed;
    }

    // 이 프로젝트에서는 물리를 고정 시간 1/60으로 계산하므로 지난 시간을 누적해서 1/60보다 크면 Step()을 호출한다. Step()은 PhysX의 simulate()과 fetchResults()를 호출한다.
    m_Accumulator += elapsedSeconds;

    uint32_t steps = 0;

    // 1/60초가 쌓일 때마다 물리를 한번 진행한다. MaxSubsteps를 넘어가면 더 이상 진행하지 않고, 남은 시간은 다음 프레임으로 넘긴다.
    while (m_Accumulator + 1e-10 >= FixedDeltaTime && steps < MaxSubsteps)
    {
        Step(beforeStep);
        m_Accumulator -= FixedDeltaTime;
        ++steps;
    }

    if (m_Accumulator < 0.0)
    {
        m_Accumulator = 0.0;
    }

    m_LastSubsteps = steps;
    return steps;
}

PxRigidStatic* PhysicsWorld::CreateStaticBox(const PxTransform& pose,
    const PxVec3& halfExtents, const char* name, const PARS::PhysicsMaterialSettings& settings)
{
    if (!m_Scene)
    {
        return nullptr;
    }
    physx::PxMaterial* material = CreateBodyMaterial(settings);
    if (!material)
    {
        return nullptr;
    }
    PxRigidStatic* actor = PxCreateStatic(*m_Physics, pose, PxBoxGeometry(halfExtents), *material);
    material->release();
    if (actor)
    {
        actor->setName(name); // PhysX가 이 포인터를 보관하므로 이름 문자열은 Actor보다 오래 유지되어야 한다.
        m_Scene->addActor(*actor);
    }
    return actor;
}

PxRigidDynamic* PhysicsWorld::CreateDynamicBox(const PxTransform& pose,
    const PxVec3& halfExtents, float density, const char* name)
{
    if (!m_Scene)
    {
        return nullptr;
    }
    PxRigidDynamic* actor = PxCreateDynamic(*m_Physics, pose,
        PxBoxGeometry(halfExtents), *m_Material, density);
    if (actor)
    {
        actor->setName(name);
        m_Scene->addActor(*actor);
    }
    return actor;
}

PhysicsQueryCapsule* PhysicsWorld::CreateQueryCapsule(const PxVec3& centre,
    float radius, float halfHeight)
{
    if (!m_Scene || !std::isfinite(radius) || !std::isfinite(halfHeight) ||
        radius <= 0 || halfHeight <= radius || !centre.isFinite())
    {
        return nullptr;
    }
    std::unique_ptr<PhysicsQueryCapsule> capsule = std::make_unique<PhysicsQueryCapsule>();
    capsule->centre = centre;
    capsule->radius = radius;
    capsule->halfHeight = halfHeight;
    PhysicsQueryCapsule* result = capsule.get();
    m_QueryCapsules.push_back(std::move(capsule));
    return result;
}

void PhysicsWorld::DestroyQueryCapsule(PhysicsQueryCapsule* capsule)
{
    m_QueryCapsules.erase(std::remove_if(m_QueryCapsules.begin(), m_QueryCapsules.end(),
                              [capsule](const std::unique_ptr<PhysicsQueryCapsule>& entry) -> bool
                              {
        return entry.get() == capsule;
    }),
        m_QueryCapsules.end());
}

namespace
{
    constexpr float CapsuleSkin = .02f, SweepEpsilon = .0002f, WalkableNormal = .70710678f;
    PxCapsuleGeometry CapsuleGeometry(const PhysicsQueryCapsule& capsule, float skin = 0)
    {
        return PxCapsuleGeometry(capsule.radius + skin, capsule.halfHeight - capsule.radius);
    }
    PxTransform CapsulePose(const PxVec3& centre)
    {
        return PxTransform(centre, PxQuat(PxHalfPi, PxVec3(0, 0, 1)));
    } // PhysX의 로컬 X축을 PARS의 +Y축에 맞춘다.

    class OwnerQueryFilter : public PxQueryFilterCallback
    {
    public:
        explicit OwnerQueryFilter(const void* owner)
            : ignoredOwner(owner)
        {
        }

    public:
        PxQueryHitType::Enum preFilter(const PxFilterData&, const PxShape* shape,
            const PxRigidActor* actor, PxHitFlags&) override
        {
            return shape->getFlags().isSet(PxShapeFlag::eTRIGGER_SHAPE) ||
                    (ignoredOwner && actor->userData == ignoredOwner) ||
                    (cameraProbe && (shape->getQueryFilterData().word0 & PhysicsWorld::CharacterQueryFlag) != 0) ||
                    (ignoredCharacterFlags != 0 && (shape->getSimulationFilterData().word3 & ignoredCharacterFlags) != 0)
                ? PxQueryHitType::eNONE
                : PxQueryHitType::eBLOCK;
        }
        PxQueryHitType::Enum postFilter(const PxFilterData&, const PxQueryHit& hit,
            const PxShape*, const PxRigidActor*) override
        {
            const PxSweepHit& sweep = static_cast<const PxSweepHit&>(hit);
            // 바닥과 접촉해도 접선 방향 이동이나 바닥에서 멀어지는 이동은 막지 않는다.
            return (!verticalOnly || PxAbs(sweep.normal.y) >= WalkableNormal) && sweep.normal.dot(direction) < -1e-5f
                ? PxQueryHitType::eBLOCK
                : PxQueryHitType::eNONE;
        }

    public:
        const void* ignoredOwner;
        PxVec3 direction{0};
        uint32_t ignoredCharacterFlags = 0;
        bool verticalOnly = false;
        bool cameraProbe = false;
    };

    bool BlocksQueryCapsule(const PhysicsQueryCapsule& moving, const PhysicsQueryCapsule& other)
    {
        // 피격자는 플레이어의 이동 캡슐에 먼저 막히지 않아야 몸통끼리 실제로 접촉할 수 있다.
        return &moving != &other && !(moving.characterCollision == PARS::CharacterCollisionRole::RagdollReceiver &&
            other.characterCollision == PARS::CharacterCollisionRole::ImpactCapsule);
    }

    // 로컬 버퍼 용량보다 충돌 결과가 많은 씬에서도 모든 겹침을 처리한다.
    class CapsulePenetration : public PxOverlapCallback
    {
    public:
        CapsulePenetration(const PhysicsQueryCapsule& capsule, bool verticalOnly = false)
            : PxOverlapCallback(hits, 32),
              geometry(CapsuleGeometry(capsule, CapsuleSkin)), pose(CapsulePose(capsule.centre)), verticalOnly(verticalOnly)
        {
        }

    public:
        void Consider(const PxGeometry& other, const PxTransform& otherPose)
        {
            PxVec3 normal;
            float depth;
            if (PxGeometryQuery::computePenetration(normal, depth, geometry, pose, other, otherPose) && depth > deepest &&
                (!verticalOnly || PxAbs(normal.y) >= WalkableNormal))
            {
                deepest = depth;
                direction = normal;
            }
        }
        PxAgain processTouches(const PxOverlapHit* buffer, PxU32 count) override
        {
            for (PxU32 i = 0; i < count; ++i)
            {
                Consider(buffer[i].shape->getGeometry(), PxShapeExt::getGlobalPose(*buffer[i].shape, *buffer[i].actor));
            }
            return true;
        }
        void finalizeQuery() override
        {
            processTouches(touches, nbTouches);
        }

    public:
        PxCapsuleGeometry geometry;
        PxTransform pose;
        float deepest = 0;
        PxVec3 direction{0};

    private:
        PxOverlapHit hits[32];
        bool verticalOnly;
    };
}

float PhysicsWorld::SweepSphereDistance(const PxVec3& origin, const PxVec3& displacement,
    float radius, const void* ignoredOwner, SphereSweepPurpose purpose) const
{
    const float distance = displacement.magnitude();
    if (!origin.isFinite() || !displacement.isFinite() || !std::isfinite(distance) ||
        !std::isfinite(radius) || radius <= 0 || distance < 1e-6f)
    {
        return 0;
    }
    if (!m_Scene)
    {
        return distance;
    }
    const PxSphereGeometry geometry(radius);
    const PxTransform pose(origin);
    const PxVec3 direction = displacement / distance;
    OwnerQueryFilter filter(ignoredOwner);
    filter.cameraProbe = purpose == SphereSweepPurpose::Camera;
    PxSweepBuffer hit;
    m_Scene->sweep(geometry, pose, direction, distance, hit, PxHitFlag::eDEFAULT,
        PxQueryFilterData(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER), &filter);
    float allowed = hit.hasBlock ? PxClamp(hit.block.distance, 0.0f, distance) : distance;
    if (purpose != SphereSweepPurpose::Gameplay)
    {
        return allowed;
    }
    // 이동용 캡슐은 씬에 PxActor를 만들지 않으므로 별도로 검사한다.
    for (const std::unique_ptr<PhysicsQueryCapsule>& capsule : m_QueryCapsules)
    {
        if (ignoredOwner && capsule->owner == ignoredOwner)
        {
            continue;
        }
        PxGeomSweepHit candidate;
        if (PxGeometryQuery::sweep(direction, distance, geometry, pose,
                CapsuleGeometry(*capsule), CapsulePose(capsule->centre), candidate, PxHitFlag::eDEFAULT))
        {
            allowed = PxMin(allowed, PxMax(0.0f, candidate.distance));
        }
    }
    return PxMin(allowed, distance);
}

bool PhysicsWorld::Raycast(const PxVec3& origin, const PxVec3& displacement,
    PxRaycastHit& hit, const void* ignoredOwner) const
{
    const float distance = displacement.magnitude();
    if (!m_Scene || !origin.isFinite() || !displacement.isFinite() ||
        !std::isfinite(distance) || distance < 1e-6f)
    {
        return false;
    }
    OwnerQueryFilter filter(ignoredOwner);
    PxRaycastBuffer result;
    // OwnerQueryFilter의 postFilter는 스윕 전용이다. 레이는 preFilter만 사용한다.
    m_Scene->raycast(origin, displacement / distance, distance, result, PxHitFlag::eDEFAULT,
        PxQueryFilterData(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER), &filter);
    if (!result.hasBlock)
    {
        return false;
    }
    hit = result.block;
    return true;
}

PhysicsWorld::CapsuleMoveResult PhysicsWorld::MoveQueryCapsule(PhysicsQueryCapsule& capsule, const PxVec3& displacement,
    bool blockHorizontal, bool blockCharacters)
{
    CapsuleMoveResult result;
    if (!m_Scene || !capsule.centre.isFinite() || !displacement.isFinite())
    {
        return result;
    }
    OwnerQueryFilter filter(capsule.owner);
    filter.verticalOnly = !blockHorizontal;
    const bool blockMovementCapsules = blockCharacters && capsule.characterCollision != PARS::CharacterCollisionRole::ImpactCapsule;
    if (!blockMovementCapsules)
    {
        filter.ignoredCharacterFlags = CharacterImpactFilterFlag;
    }
    else if (capsule.characterCollision == PARS::CharacterCollisionRole::RagdollReceiver)
    {
        // 상대가 래그돌로 바뀌어 PA가 씬 쿼리에 들어와도 전용 몸통 충돌이 계속 담당한다.
        filter.ignoredCharacterFlags = CharacterCapsuleOwnerFilterFlag;
    }
    if (!blockHorizontal)
    {
        // 수평 입력은 그대로 적용하고, 새 위치에서 지면/천장과의 수직 충돌만 해결한다.
        capsule.centre += PxVec3(displacement.x, 0, displacement.z);
    }
    // 스윕을 시도하기 전에 생성/순간이동으로 발생한 파고듦을 해결한다.
    for (int iteration = 0; iteration < 8; ++iteration)
    {
        CapsulePenetration overlaps(capsule, !blockHorizontal);
        m_Scene->overlap(overlaps.geometry, overlaps.pose, overlaps,
            PxQueryFilterData(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::eNO_BLOCK), &filter);
        for (const std::unique_ptr<PhysicsQueryCapsule>& other : m_QueryCapsules)
        {
            if (blockHorizontal && blockMovementCapsules && BlocksQueryCapsule(capsule, *other))
            {
                overlaps.Consider(CapsuleGeometry(*other), CapsulePose(other->centre));
            }
        }
        if (overlaps.deepest <= 0)
        {
            break;
        }
        if (blockHorizontal)
        {
            capsule.centre += overlaps.direction * PxMin(overlaps.deepest + SweepEpsilon, 2.0f);
        }
        else
        {
            // 경사면에서도 수평 위치를 밀어내지 않고 필요한 높이만 복구한다.
            capsule.centre.y += PxClamp((overlaps.deepest + SweepEpsilon) / overlaps.direction.y, -2.0f, 2.0f);
        }
    }

    const std::function<bool(const physx::PxVec3&, const physx::PxVec3&, physx::PxGeomSweepHit&)> sweep = [&](const PxVec3& origin, const PxVec3& delta, PxGeomSweepHit& hit) -> bool
    {
        const float distance = delta.magnitude();
        if (distance < 1e-6f)
        {
            return false;
        }
        filter.direction = delta / distance;
        PxSweepBuffer buffer;
        const physx::PxCapsuleGeometry geometry = CapsuleGeometry(capsule, CapsuleSkin);
        const physx::PxTransform pose = CapsulePose(origin);
        const PxHitFlags flags = PxHitFlag::eDEFAULT | PxHitFlag::eMTD;
        m_Scene->sweep(geometry, pose, filter.direction, distance, buffer, flags,
            PxQueryFilterData(PxQueryFlag::eSTATIC | PxQueryFlag::eDYNAMIC | PxQueryFlag::ePREFILTER | PxQueryFlag::ePOSTFILTER), &filter);
        bool found = buffer.hasBlock;
        if (found)
        {
            hit = buffer.block;
        }
        // 다른 캐릭터도 프록시 바디를 등록하지 않고 쿼리 형상으로만 처리한다.
        for (const std::unique_ptr<PhysicsQueryCapsule>& other : m_QueryCapsules)
        {
            if (!blockHorizontal || !blockMovementCapsules || !BlocksQueryCapsule(capsule, *other))
            {
                continue;
            }
            PxGeomSweepHit candidate;
            if (PxGeometryQuery::sweep(filter.direction, distance, geometry, pose,
                    CapsuleGeometry(*other), CapsulePose(other->centre), candidate, flags) &&
                candidate.normal.dot(filter.direction) < -1e-5f && (!found || candidate.distance < hit.distance))
            {
                hit = candidate;
                found = true;
            }
        }
        return found;
    };
    physx::PxVec3 (*const travel)(const physx::PxVec3&, const physx::PxGeomSweepHit&) = [](const PxVec3& delta, const PxGeomSweepHit& hit) -> physx::PxVec3
    {
        // 스윕 형상에 이미 접촉 여유 두께가 포함되어 있으므로 충돌 지점에서 정확히 멈춘다.
        // 간격을 추가하면 기존 캐릭터의 발 높이가 달라진다.
        return delta.getNormalized() * PxMax(0.0f, hit.distance);
    };
    PxGeomSweepHit floor;
    const bool floorContact = displacement.y <= 0 && sweep(capsule.centre, PxVec3(0, -.04f, 0), floor);
    const bool wasGrounded = floorContact && floor.normal.y >= WalkableNormal;
    const PxVec3 horizontal(displacement.x, 0, displacement.z);
    bool stepped = false;
    PxGeomSweepHit obstruction;
    if (blockHorizontal && floorContact && floor.normal.y > .01f && sweep(capsule.centre, horizontal, obstruction) && obstruction.normal.y < WalkableNormal)
    {
        // 기존의 25cm 계단 허용 높이를 유지한다. 세 이동 구간이 모두 막히지 않아야 하고
        // 착지면도 걸을 수 있어야 한다. 낮은 천장을 뚫고 올라가지 않도록 한다.
        const float stepHeight = PxMin(.25f, capsule.halfHeight);
        const PxVec3 up(0, stepHeight, 0), down(0, -stepHeight - .04f, 0);
        // 매우 짧은 고정 스텝 이동에서 둥근 캡슐/계단 모서리의 법선 때문에 거부하지 않도록,
        // 발판에 캡슐 바닥 영역 전체가 걸리도록 더 앞쪽까지 탐색한다.
        const PxVec3 forward = horizontal + horizontal.getNormalized() * (capsule.radius + CapsuleSkin);
        PxGeomSweepHit hit;
        if (!sweep(capsule.centre, up, hit) && !sweep(capsule.centre + up, forward, hit) &&
            sweep(capsule.centre + up + forward, down, hit) && hit.normal.y >= WalkableNormal)
        {
            capsule.centre += up + horizontal + travel(down, hit);
            stepped = true;
            result.grounded = true;
        }
    }
    const std::function<void(physx::PxVec3, bool)> slide = [&](PxVec3 remaining, bool vertical) -> void
    {
        for (int iteration = 0; iteration < 8 && remaining.magnitudeSquared() > 1e-10f; ++iteration)
        {
            PxGeomSweepHit hit;
            if (!sweep(capsule.centre, remaining, hit))
            {
                capsule.centre += remaining;
                break;
            }
            const physx::PxVec3 moved = travel(remaining, hit);
            capsule.centre += moved;
            remaining -= moved;
            PxVec3 normal = hit.normal;
            if (normal.y >= WalkableNormal)
            {
                result.grounded = true;
                if (vertical)
                {
                    break; // 지면 지지가 중력을 받아내므로 내리막으로 미끄러지지 않는다.
                }
            }
            else if (normal.y < -.01f)
            {
                result.ceiling = true;
                if (vertical)
                {
                    break;
                }
            }
            else
            {
                result.wall = true;
                // 가파른 경사는 벽처럼 처리해 전진 입력이 상승 속도로 바뀌지 않게 한다.
                // 걸을 수 있는 경사는 실제 법선을 유지한다.
                if (!vertical)
                {
                    normal.y = 0;
                    normal.normalize();
                }
            }
            remaining -= normal * PxMin(0.0f, remaining.dot(normal));
        }
    };
    if (!stepped)
    {
        if (blockHorizontal)
        {
            slide(horizontal, false);
        }
        slide(PxVec3(0, displacement.y, 0), true);
    }
    if (displacement.y <= 0)
    {
        const PxVec3 down(0, wasGrounded ? -.29f : -.002f, 0);
        if (sweep(capsule.centre, down, floor) && floor.normal.y >= WalkableNormal)
        {
            capsule.centre += travel(down, floor);
            result.grounded = true;
        }
    }
    return result;
}

void PhysicsWorld::GetCapsuleDebugLines(std::vector<PxDebugLine>& lines) const
{
    lines.clear();
    if (!m_CapsuleDebugVisible)
    {
        return;
    }
    constexpr PxU32 color = 0xffe8b84a;
    for (const std::unique_ptr<PhysicsQueryCapsule>& capsule : m_QueryCapsules)
    {
        const PxVec3 centre = capsule->centre;
        const float radius = capsule->radius, halfCylinder = capsule->halfHeight - radius;
        const std::function<void(const physx::PxVec3&, const physx::PxVec3&)> line = [&](const PxVec3& a, const PxVec3& b) -> void
        {
            lines.emplace_back(centre + a, centre + b, color);
        };
        for (int end : {-1, 1})
        {
            const float y = end * halfCylinder;
            for (int segment = 0; segment < 24; ++segment)
            {
                const float a = segment * PxTwoPi / 24, b = (segment + 1) * PxTwoPi / 24;
                line(PxVec3(radius * std::cos(a), y, radius * std::sin(a)), PxVec3(radius * std::cos(b), y, radius * std::sin(b)));
            }
            for (int plane = 0; plane < 2; ++plane)
            {
                for (int segment = 0; segment < 12; ++segment)
                {
                    const float a = segment * PxPi / 12, b = (segment + 1) * PxPi / 12;
                    const PxVec3 p(radius * std::cos(a), y + end * radius * std::sin(a), 0);
                    const PxVec3 q(radius * std::cos(b), y + end * radius * std::sin(b), 0);
                    line(plane ? PxVec3(0, p.y, p.x) : p, plane ? PxVec3(0, q.y, q.x) : q);
                }
            }
        }
        for (int side = 0; side < 4; ++side)
        {
            const float a = side * PxHalfPi, x = radius * std::cos(a), z = radius * std::sin(a);
            line(PxVec3(x, -halfCylinder, z), PxVec3(x, halfCylinder, z));
        }
    }
}

void PhysicsWorld::SetPvdSceneQueries(bool enabled)
{
    if (m_Scene)
    {
        if (physx::PxPvdSceneClient* client = m_Scene->getScenePvdClient())
        {
            client->setScenePvdFlag(PxPvdSceneFlag::eTRANSMIT_SCENEQUERIES, enabled);
        }
    }
}

PxMaterial* PhysicsWorld::CreateBodyMaterial(const PARS::PhysicsMaterialSettings& settings)
{
    if (!m_Physics || !m_Material || !settings.IsValid())
    {
        return nullptr;
    }
    const PARS::PhysicsMaterialSettings defaults;
    if (settings.staticFriction == defaults.staticFriction && settings.dynamicFriction == defaults.dynamicFriction &&
        settings.restitution == defaults.restitution && settings.frictionCombine == defaults.frictionCombine)
    {
        m_Material->acquireReference();
        return m_Material;
    }
    physx::PxMaterial* material = m_Physics->createMaterial(settings.staticFriction, settings.dynamicFriction, settings.restitution);
    if (material)
    {
        const PxCombineMode::Enum modes[] = {PxCombineMode::eAVERAGE, PxCombineMode::eMIN, PxCombineMode::eMULTIPLY, PxCombineMode::eMAX};
        material->setFrictionCombineMode(modes[static_cast<unsigned>(settings.frictionCombine)]);
    }
    return material;
}

PxRigidDynamic* PhysicsWorld::CreateDynamicBody(const PxTransform& pose, const PxGeometry& geometry, float mass, const char* name,
    const PARS::PhysicsMaterialSettings& settings)
{
    if (!m_Scene || !pose.isValid() || !std::isfinite(mass) || mass <= 0)
    {
        return nullptr;
    }
    physx::PxMaterial* material = CreateBodyMaterial(settings);
    if (!material)
    {
        return nullptr;
    }
    physx::PxRigidDynamic* body = PxCreateDynamic(*m_Physics, pose, geometry, *material, 1.0f);
    material->release(); // The shape retains its own material reference.
    if (!body)
    {
        return nullptr;
    }
    if (!PxRigidBodyExt::setMassAndUpdateInertia(*body, mass))
    {
        body->release();
        return nullptr;
    }
    body->setName(name);
    body->setSolverIterationCounts(32, 8);
    body->setAngularDamping(.3f);
    body->setLinearDamping(.05f);
    body->setMaxAngularVelocity(20);
    body->setMaxDepenetrationVelocity(3);
    m_Scene->addActor(*body);
    return body;
}

PxArticulationReducedCoordinate* PhysicsWorld::CreateArticulation()
{
    return m_Scene ? m_Physics->createArticulationReducedCoordinate() : nullptr;
}

PxArticulationLink* PhysicsWorld::CreateArticulationLink(PxArticulationReducedCoordinate& articulation,
    PxArticulationLink* parent, const PxTransform& pose, const PxGeometry& geometry, float mass, const char* name,
    const PARS::PhysicsMaterialSettings& settings)
{
    if (!pose.isValid() || !std::isfinite(mass) || mass <= 0)
    {
        return nullptr;
    }
    physx::PxMaterial* material = CreateBodyMaterial(settings);
    if (!material)
    {
        return nullptr;
    }
    physx::PxArticulationLink* link = articulation.createLink(parent, pose);
    if (!link)
    {
        material->release();
        return nullptr;
    }
    physx::PxShape* shape = PxRigidActorExt::createExclusiveShape(*link, geometry, *material);
    material->release();
    if (!shape || !PxRigidBodyExt::setMassAndUpdateInertia(*link, mass))
    {
        link->release();
        return nullptr;
    }
    link->setName(name);
    link->setLinearDamping(.05f);
    link->setAngularDamping(.3f);
    link->setMaxAngularVelocity(20);
    link->setMaxDepenetrationVelocity(3);
    return link;
}

bool PhysicsWorld::AddArticulation(PxArticulationReducedCoordinate& articulation)
{
    if (!m_Scene || articulation.getScene())
    {
        return false;
    }
    m_Scene->addArticulation(articulation);
    return articulation.getScene() == m_Scene;
}

bool PhysicsWorld::AddRigidBody(PxRigidDynamic& body)
{
    if (!m_Scene || body.getScene())
    {
        return false;
    }
    m_Scene->addActor(body);
    return body.getScene() == m_Scene;
}

PxD6Joint* PhysicsWorld::CreateJoint(PxRigidActor& parent, const PxTransform& parentFrame,
    PxRigidActor& child, const PxTransform& childFrame)
{
    if (!m_Physics || parent.getScene() != m_Scene || child.getScene() != m_Scene)
    {
        return nullptr;
    }
    return PxD6JointCreate(*m_Physics, &parent, parentFrame, &child, childFrame);
}

uint32_t PhysicsWorld::GetDynamicBodyCount() const
{
    if (!m_Scene)
    {
        return 0;
    }
    uint32_t count = m_Scene->getNbActors(PxActorTypeFlag::eRIGID_DYNAMIC);
    std::vector<PxArticulationReducedCoordinate*> articulations(m_Scene->getNbArticulations());
    m_Scene->getArticulations(articulations.data(), static_cast<PxU32>(articulations.size()));
    for (const physx::PxArticulationReducedCoordinate* articulation : articulations)
    {
        count += articulation->getNbLinks();
    }
    return count;
}

uint32_t PhysicsWorld::GetConstraintCount() const
{
    return m_Scene ? m_Scene->getNbConstraints() : 0;
}
