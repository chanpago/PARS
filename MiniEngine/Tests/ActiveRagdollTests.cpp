#include "../Model/Ragdoll.h"
#include <algorithm>
#include <cstddef>
#include "../Model/PhysicsPose.h"
#include "../Core/PhysicsWorld.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>
#include <functional>

using namespace Math;
using namespace PARS;
using namespace physx;

void RunSupportAnkleDriveTests()
{
    const std::function<void(bool, const char*)> check = [](bool valid, const char* message) -> void
    {
        if (!valid)
        {
            std::fprintf(stderr, "FAIL: %s\n", message);
            std::exit(1);
        }
    };
    PhysicsWorld world;
    check(world.Initialize(false), "Initialize ankle support test");
    PxRigidStatic* floor = world.CreateStaticBox(PxTransform(PxVec3(0, -.1f, 0)), PxVec3(4, .1f, 4), "floor");
    check(floor != nullptr, "Create ankle support floor");
    PhysicsAsset asset;
    PhysicsBody root;
    root.bone = "root";
    root.shape = PhysicsShapeType::Box;
    root.halfExtents = XMFLOAT3(.1f, .1f, .1f);
    root.mass = 20.0f;
    PhysicsBody left = root;
    left.bone = "left_foot";
    left.halfExtents = XMFLOAT3(.08f, .05f, .15f);
    left.mass = 2.0f;
    PhysicsBody right = left;
    right.bone = "right_foot";
    asset.bodies = {root, left, right};
    const std::vector<std::string> names{root.bone, left.bone, right.bone};
    const std::vector<Matrix4> pose{
        Matrix4(OrthogonalTransform(Quaternion(kIdentity), Vector3(0, 1, 0))),
        Matrix4(OrthogonalTransform(Quaternion(kIdentity), Vector3(-.2f, .05f, 0))),
        Matrix4(OrthogonalTransform(Quaternion(kIdentity), Vector3(.2f, .05f, 0)))};
    for (size_t side = 0; side < 2; ++side)
    {
        PhysicsConstraint joint;
        joint.parentBone = root.bone;
        joint.childBone = names[side + 1];
        joint.twist = PhysicsJointMotion::Free;
        joint.swingY = PhysicsJointMotion::Free;
        joint.swingZ = PhysicsJointMotion::Free;
        joint.SetWorldFrame(pose[0], pose[side + 1], pose[side + 1]);
        asset.constraints.push_back(joint);
    }
    ConfigureDefaultDrives(asset);
    Ragdoll ragdoll;
    std::string error;
    check(ragdoll.Create(world, asset, names, pose, Vector3(kZero), error) && ragdoll.UsesArticulation(),
        "Create articulated ankle test fixture");
    ragdoll.SetDrivesEnabled(true);
    ragdoll.SetFootDrivenSupport(true);
    std::array<RagdollSupportContact, 2> contacts;
    for (size_t side = 0; side < contacts.size(); ++side)
    {
        contacts[side].body = static_cast<int>(side + 1);
        contacts[side].grounded = true;
        contacts[side].position = PxVec3(side == 0 ? -.2f : .2f, 0, 0);
        contacts[side].ankleDriveBlendTime = 0;
    }
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Initialize support drive targets");
    PxArticulationReducedCoordinate* articulation = nullptr;
    check(floor->getScene()->getArticulations(&articulation, 1) == 1, "Find ankle articulation");
    PxArticulationLink* links[3]{};
    articulation->getLinks(links, 3);
    std::array<PxArticulationJointReducedCoordinate*, 2> joints{};
    for (PxArticulationLink* link : links)
    {
        for (size_t side = 0; side < joints.size(); ++side)
        {
            if (names[side + 1] == link->getName())
            {
                joints[side] = link->getInboundJoint();
            }
        }
    }
    check(joints[0] != nullptr && joints[1] != nullptr, "Find both foot drives");
    const PxArticulationDrive baseline = joints[0]->getDriveParams(PxArticulationAxis::eTWIST);
    check(baseline.stiffness > 0 && baseline.damping > 0, "Baseline ankle PD is enabled");
    contacts[0].ankleDriveBoost = .5f;
    contacts[1].ankleDriveBoost = .5f;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Apply shared-load ankle gain");
    const PxArticulationDrive shared = joints[0]->getDriveParams(PxArticulationAxis::eTWIST);
    check(std::abs(shared.stiffness / baseline.stiffness - 1.25f) < 1e-5f &&
            std::abs(shared.damping / baseline.damping - 1.25f) < 1e-5f,
        "Half body weight increases both actual PhysX PD coefficients by one quarter");
    contacts[0].position.y = .2f;
    contacts[1].position.x = .6f;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error) &&
        std::abs(ragdoll.GetSupportLoads().fractions[0] - .75f) < 1e-5f &&
        std::abs(ragdoll.GetSupportLoads().fractions[1] - .25f) < 1e-5f,
        "Feet at different heights share the Jacobian load according to the horizontal COM projection");
    contacts[0].maximumLoadFraction = .05f;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error) &&
        std::abs(ragdoll.GetSupportLoads().fractions[0] - .05f) < 1e-5f &&
        std::abs(ragdoll.GetSupportLoads().fractions[1] - .95f) < 1e-5f,
        "A light touchdown accepts only its measured share and leaves the rest on the planted foot");
    contacts[0].maximumLoadFraction = 1.0f;
    contacts[0].position.y = 0;
    contacts[1].position.x = .2f;
    contacts[0].loadWeight = 0;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Release intended load without erasing real foot contact");
    check(contacts[0].grounded && ragdoll.GetSupportLoads().fractions[0] == 0 &&
            ragdoll.GetSupportLoads().fractions[1] == 1 && ragdoll.GetSupportLoads().forces[0].y == 0 &&
            joints[0]->getDriveParams(PxArticulationAxis::eTWIST).stiffness == baseline.stiffness,
        "An unloaded contact receives no standing load target or ankle boost");
    contacts[0].loadWeight = .25f;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error) &&
            std::abs(ragdoll.GetSupportLoads().fractions[0] - .2f) < 1e-5f &&
            std::abs(ragdoll.GetSupportLoads().fractions[1] - .8f) < 1e-5f,
        "A partial load request redistributes expected support while preserving total body weight");
    contacts[0].loadWeight = 1;
    contacts[1].grounded = false;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Transfer support to one foot");
    const PxArticulationDrive single = joints[0]->getDriveParams(PxArticulationAxis::eTWIST);
    check(std::abs(single.stiffness / baseline.stiffness - 1.5f) < 1e-5f &&
            std::abs(single.damping / baseline.damping - 1.5f) < 1e-5f &&
            ragdoll.GetSupportLoads().ankleDriveScales[1] == 1.0f,
        "A single supporting ankle receives full gain while the swing foot remains unboosted");
    const float singleForce = ragdoll.GetSupportLoads().forces[0].y;
    for (const float measuredForce : {0.0f, 80.0f, 100.0f, 1.2f * singleForce})
    {
        contacts[0].measuredStanceForce = measuredForce;
        ragdoll.SetSupportContacts(contacts);
        check(ragdoll.UpdateDriveTargets(pose, 0, error) &&
            std::abs(ragdoll.GetSupportLoads().forces[0].y - measuredForce) < 1e-4f &&
            ragdoll.GetSupportLoads().forces[1].isZero() &&
            joints[0]->getDriveParams(PxArticulationAxis::eTWIST).stiffness == single.stiffness,
            "Single support uses the measured vertical force without changing ankle stiffness");
    }
    contacts[0].grounded = false;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error) && ragdoll.GetSupportLoads().forces[0].isZero() &&
        ragdoll.GetSupportLoads().forces[1].isZero(), "Loss of both contacts immediately clears support forces");
    contacts[0].grounded = true;
    contacts[0].maximumLoadFraction = .4f;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error) &&
        std::abs(ragdoll.GetSupportLoads().forces[0].y / singleForce - .4f) < 1e-5f &&
        ragdoll.GetSupportLoads().forces[1].isZero(),
        "A missed landing leaves its share unsupported and creates no reaction at the airborne foot");
    contacts[0].maximumLoadFraction = 1.0f;
    contacts[0].measuredStanceForce = -1.0f;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.SetJointPdScale(.20f) && ragdoll.UpdateDriveTargets(pose, 0, error),
        "Apply the full-body PD scale to a loaded ankle");
    const PxArticulationDrive faded = joints[0]->getDriveParams(PxArticulationAxis::eTWIST);
    check(std::abs(faded.stiffness / single.stiffness - .20f) < 1e-5f &&
        std::abs(faded.damping / single.damping - .20f) < 1e-5f,
        "Both actual ankle PD gains fall to twenty percent of the loaded gains");
    check(ragdoll.SetJointPdScale(1.0f), "Restore full-body PD strength");

    // 하중 작용점을 발목 앞에 두어 같은 자세에서도 0이 아닌 지지 토크를 읽는다.
    contacts[0].position.z = .1f;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Apply the offset foot load");
    PxArticulationCache* torqueCache = articulation->createCache();
    check(torqueCache != nullptr, "Read the applied leg support torques");
    articulation->copyInternalStateToCache(*torqueCache, PxArticulationCacheFlag::eFORCE);
    const std::vector<float> fullTorques(torqueCache->jointForce, torqueCache->jointForce + articulation->getDofs());
    check(std::any_of(fullTorques.begin(), fullTorques.end(), [](float torque) -> bool
    {
        return std::abs(torque) > .1f;
    }), "The offset load produces a measurable leg torque");
    const PxVec3 fullLoad = ragdoll.GetSupportLoads().forces[0];
    for (const float scale : {.5f, 0.0f, 1.0f})
    {
        check(ragdoll.SetJointPdScale(scale) && ragdoll.SetPelvisHeightSupportScale(scale) &&
            ragdoll.UpdateDriveTargets(pose, 0, error), "Fade and restore the active leg support");
        articulation->copyInternalStateToCache(*torqueCache, PxArticulationCacheFlag::eFORCE);
        for (size_t dof = 0; dof < fullTorques.size(); ++dof)
        {
            check(std::abs(torqueCache->jointForce[dof] - fullTorques[dof] * scale) < 1e-4f,
                "Each applied leg torque follows the dying scale exactly once");
        }
        check((ragdoll.GetSupportLoads().forces[0] - fullLoad).magnitude() < 1e-5f,
            "Fading leg torque preserves the input foot load");
    }
    torqueCache->release();
    contacts[0].position.z = 0;
    contacts[0].ankleDriveBoost = 0;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Disable ankle gain");
    check(joints[0]->getDriveParams(PxArticulationAxis::eTWIST).stiffness == baseline.stiffness,
        "Zero boost restores the original drive coefficient");
    contacts[0].ankleDriveBoost = .5f;
    contacts[0].ankleDriveBlendTime = .08f;
    contacts[0].measuredStanceForce = 0.0f;
    ragdoll.SetSupportContacts(contacts);
    check(ragdoll.UpdateDriveTargets(pose, 0, error) && ragdoll.GetSupportLoads().ankleDriveScales[0] == 1.0f,
        "A zero-time settings update does not advance gain blending");
    check(ragdoll.UpdateDriveTargets(pose, 1.0f / 60.0f, error) &&
            ragdoll.GetSupportLoads().ankleDriveScales[0] > 1.0f && ragdoll.GetSupportLoads().ankleDriveScales[0] < 1.5f,
        "Load transfer blends rather than jumping to full ankle strength");
    ragdoll.SetSupportContacts({});
    check(ragdoll.UpdateDriveTargets(pose, 1.0f / 60.0f, error) &&
            ragdoll.GetSupportLoads().ankleDriveScales[0] == 1.0f &&
            ragdoll.GetSupportLoads().ankleDriveScales[1] == 1.0f,
        "Lost support clears all ankle gain");
    check(world.GetErrorCount() == 0, "Support gain updates have no PhysX errors");
    std::puts("PASS: support ankle gains, load transfer, swing isolation, blending and disable");

    // 검사 축의 힘 게인을 고정해 발 위치에 따른 유효 관성 변화와 피격 배율을 분리한다.
    for (PhysicsConstraint& constraint : asset.constraints)
    {
        constraint.drives[0].useAcceleration = false;
        constraint.drives[0].stiffness = 120;
        constraint.drives[0].damping = 16;
    }
    check(asset.UsesArticulation() && ragdoll.ApplyDriveSettings(asset, error) && ragdoll.UpdateDriveTargets(pose, 0, error),
        "Configure projectile drive test");
    const float fullLeft = joints[0]->getDriveParams(PxArticulationAxis::eTWIST).stiffness;
    const float fullLeftDamping = joints[0]->getDriveParams(PxArticulationAxis::eTWIST).damping;
    const float fullRight = joints[1]->getDriveParams(PxArticulationAxis::eTWIST).stiffness;
    const float dt = static_cast<float>(PhysicsWorld::FixedDeltaTime);
    RagdollBodyImpulse hit;
    hit.body = 1;
    hit.position = PxVec3(-.2f, .05f, 0);
    hit.impulse = PxVec3(0, 0, 20);
    ragdoll.UpdateImpactReaction({hit}, dt);
    check(ragdoll.UpdateDriveTargets(pose, 0, error) && joints[0]->getDriveParams(PxArticulationAxis::eTWIST).stiffness == fullLeft,
        "Ordinary contact preserves joint stiffness");
    world.Step();
    hit.fromProjectile = true;
    ragdoll.UpdateImpactReaction({hit}, dt);
    ragdoll.UpdateImpactReaction({}, 1.0f);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Apply projectile drive response");
    const float struck = joints[0]->getDriveParams(PxArticulationAxis::eTWIST).stiffness;
    check(struck > 0 && struck < .1f * fullLeft && joints[1]->getDriveParams(PxArticulationAxis::eTWIST).stiffness == fullRight,
        "A strong hit yields only the struck limb and a repeated call in the same step cannot age it");
    for (unsigned step = 1; step <= 21; ++step)
    {
        world.Step();
        ragdoll.UpdateImpactReaction({}, dt);
        check(ragdoll.UpdateDriveTargets(pose, dt, error), "Advance projectile drive recovery");
        if (step == 10)
        {
            const float recovering = joints[0]->getDriveParams(PxArticulationAxis::eTWIST).stiffness;
            check(recovering > struck && recovering < fullLeft, "Struck limb recovers progressively");
        }
    }
    check(joints[0]->getDriveParams(PxArticulationAxis::eTWIST).stiffness == fullLeft && world.GetErrorCount() == 0,
        "The joint regains full stiffness after the last projectile contact");
    std::puts("PASS: projectile drive isolation, fixed-step deduplication and recovery");

    world.Step();
    hit.fromProjectile = false;
    hit.fromCharacterCapsule = true;
    hit.newCapsuleHit = true;
    ragdoll.UpdateImpactReaction({hit}, dt);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Apply the first capsule impact");
    const PxArticulationDrive capsuleDrive = joints[0]->getDriveParams(PxArticulationAxis::eTWIST);
    check(capsuleDrive.stiffness == fullLeft && capsuleDrive.damping == fullLeftDamping &&
            joints[1]->getDriveParams(PxArticulationAxis::eTWIST).stiffness == fullRight &&
            !ragdoll.GetImpactReaction().IsYielding(),
        "The first capsule hit preserves the configured joint drives and pelvis support");
    hit.newCapsuleHit = false;
    for (unsigned step = 0; step < 21; ++step)
    {
        world.Step();
        ragdoll.UpdateImpactReaction({hit}, dt);
        check(ragdoll.UpdateDriveTargets(pose, dt, error), "Track the animation during a sustained capsule push");
        const PxArticulationDrive drive = joints[0]->getDriveParams(PxArticulationAxis::eTWIST);
        check(drive.stiffness == fullLeft && drive.damping == fullLeftDamping,
            "Sustained capsule contact preserves both drive gains");
    }

    ragdoll.SetDrivesEnabled(false);
    RagdollImpactReaction warmup;
    world.Step();
    hit.newCapsuleHit = true;
    ragdoll.AdvanceImpactReaction(warmup, {hit}, dt);
    hit.newCapsuleHit = false;
    for (unsigned step = 0; step < 10; ++step)
    {
        world.Step();
        ragdoll.AdvanceImpactReaction(warmup, {hit}, dt);
    }
    check(!warmup.IsYielding(), "Capsule warmup preserves the baseline joint drives");
    ragdoll.SetDrivesEnabled(true, &warmup);
    ragdoll.UpdateImpactReaction({}, 1.0f);
    check(ragdoll.UpdateDriveTargets(pose, 0, error), "Resume joint drives in the warmup handoff step");
    const PxArticulationDrive resumed = joints[0]->getDriveParams(PxArticulationAxis::eTWIST);
    check(resumed.stiffness == fullLeft && resumed.damping == fullLeftDamping && world.GetErrorCount() == 0,
        "The first dynamic step after a capsule hit uses the baseline stiffness and damping");
    std::puts("PASS: capsule impacts preserve joint stiffness and damping through the warmup handoff");
}

namespace
{
    void Check(bool value, const char* message)
    { if (!value) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); } }
    float Difference(Quaternion a, Quaternion b)
    { return 2 * std::acos((std::min)(1.0f, std::abs(XMVectorGetX(XMVector4Dot(a, b))))); }
    Matrix4 Pose(Vector3 position, Quaternion rotation = Quaternion(kIdentity)) { return Matrix4(OrthogonalTransform(rotation, position)); }

    class SelfCollisionWorld : public PhysicsWorld
    {
    private:
        void onContact(const PxContactPairHeader& header, const PxContactPair* pairs, PxU32 count) override
        {
            const PxArticulationLink* first = header.actors[0]->is<PxArticulationLink>();
            const PxArticulationLink* second = header.actors[1]->is<PxArticulationLink>();
            if (!first || !second || &first->getArticulation() != &second->getArticulation())
            {
                return;
            }
            for (PxU32 index = 0; index < count; ++index)
            {
                if (std::strcmp(first->getName(), "root") == 0 || std::strcmp(second->getName(), "root") == 0)
                {
                    parentChildContacts += pairs[index].contactCount;
                }
                else
                {
                    siblingContacts += pairs[index].contactCount;
                }
            }
        }

    public:
        PxU32 parentChildContacts = 0;
        PxU32 siblingContacts = 0;
    };

    void TestArticulationSelfCollision()
    {
        for (int mode = 0; mode < 3; ++mode)
        {
            SelfCollisionWorld world;
            Check(world.Initialize(false), "Initialize articulation self-collision world");
            PhysicsAsset asset;
            PhysicsBody root;
            root.bone = "root";
            root.shape = PhysicsShapeType::Sphere;
            root.radius = .6f;
            PhysicsBody left = root;
            left.bone = "left";
            left.radius = .15f;
            PhysicsBody right = left;
            right.bone = "right";
            asset.bodies = {root, left, right};
            const std::vector<std::string> names{root.bone, left.bone, right.bone};
            // 부모와 자식, 형제 링크의 형상을 모두 겹쳐 실제 접촉 생성 여부를 확인한다.
            const std::vector<Matrix4> initial{
                Pose(Vector3(0, 3.2f, 0)), Pose(Vector3(-.1f, 2.7f, 0)), Pose(Vector3(.1f, 2.7f, 0))};
            for (size_t child = 1; child < names.size(); ++child)
            {
                PhysicsConstraint joint;
                joint.parentBone = root.bone;
                joint.childBone = names[child];
                joint.twist = PhysicsJointMotion::Free;
                joint.swingY = PhysicsJointMotion::Free;
                joint.swingZ = PhysicsJointMotion::Free;
                joint.SetWorldFrame(initial[0], initial[child], initial[0]);
                asset.constraints.push_back(joint);
            }
            ConfigureDefaultDrives(asset);
            Ragdoll ragdoll;
            std::string error;
            Check(ragdoll.Create(world, asset, names, initial, Vector3(kZero), error) && ragdoll.UsesArticulation(),
                "Create overlapping articulation links");
            Check(ragdoll.UpdateDriveTargets(initial, 0, error), "Set self-collision drive targets");
            ragdoll.SetDrivesEnabled(true);
            if (mode > 0)
            {
                ragdoll.SetDrivesEnabled(false);
            }
            if (mode == 2)
            {
                ragdoll.SetDrivesEnabled(true);
            }
            world.Step();
            std::printf("self_collision mode=%d sibling_contacts=%u parent_child_contacts=%u\n",
                mode, world.siblingContacts, world.parentChildContacts);
            Check(world.siblingContacts > 0, "Non-adjacent articulation links collide in active, passive and re-enabled modes");
            Check(world.parentChildContacts == 0, "Direct parent-child articulation links remain excluded from collisions");
            Check(ragdoll.IsFinite() && world.GetErrorCount() == 0, "Self-collision produces finite states without PhysX errors");
        }
    }

    std::vector<float> SampleAccelerationResponse(float massScale, float radius, bool slerp, float maxTorque, bool rotatedFrames = false)
    {
        PhysicsWorld world;
        Check(world.Initialize(false), "Initialize acceleration drive world");
        physx::PxRigidStatic* floor = world.CreateStaticBox(PxTransform(PxVec3(0, -10, 0)), PxVec3(1), "floor");
        Check(floor != nullptr, "Create acceleration test scene");
        PhysicsAsset asset;
        PhysicsBody parent;
        parent.bone = "parent";
        parent.shape = PhysicsShapeType::Sphere;
        parent.radius = radius;
        parent.mass = massScale;
        PhysicsBody child = parent;
        child.bone = "child";
        child.mass *= 2.0f;
        asset.bodies = {parent, child};
        PhysicsConstraint joint;
        joint.parentBone = parent.bone;
        joint.childBone = child.bone;
        joint.twist = PhysicsJointMotion::Free;
        joint.swingY = joint.swingZ = slerp ? PhysicsJointMotion::Free : PhysicsJointMotion::Locked;
        if (rotatedFrames)
        {
            XMStoreFloat4(&joint.parentFrame.rotation, Quaternion(Vector3(kYUnitVector), .7f));
            joint.childFrame.rotation = joint.parentFrame.rotation;
        }
        asset.constraints.push_back(joint);
        ConfigureDefaultDrives(asset);
        for (PARS::PhysicsAngularDrive& drive : asset.constraints[0].drives)
        {
            drive.maxTorque = maxTorque;
        }
        const std::vector<std::string> names{parent.bone, child.bone};
        const std::vector<Matrix4> initial{Pose(Vector3(0, 3, 0)), Pose(Vector3(0, 3, 0))};
        Ragdoll ragdoll;
        std::string error;
        Check(ragdoll.Create(world, asset, names, initial, Vector3(kZero), error), "Create acceleration drive pair");
        PxArticulationReducedCoordinate* articulation = nullptr;
        Check(ragdoll.UsesArticulation() && floor->getScene()->getArticulations(&articulation, 1) == 1,
            "Acceleration PA uses an articulation");
        PxArticulationLink* links[2]{};
        Check(articulation->getLinks(links, 2) == 2, "Find acceleration test links");
        PxRigidBody* childBody = nullptr;
        for (physx::PxArticulationLink* body : links)
        {
            body->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, true);
            body->setAngularDamping(0);
            body->setLinearDamping(0);
            if (std::strcmp(body->getName(), "child") == 0)
            {
                childBody = body;
            }
        }
        Check(childBody != nullptr, "Find child inertia for torque bound");
        // 질량과 형상만 바꾸고 외력, 바디 감쇠, 관절 오프셋의 영향을 분리해 응답을 비교한다.
        std::vector<Math::Matrix4> target = initial;
        target[1] = Pose(Vector3(0, 3, 0), Quaternion(Vector3(kXUnitVector), .5f));
        Check(ragdoll.UpdateDriveTargets(target, 0, error), "Set acceleration target without a velocity spike");
        ragdoll.SetDrivesEnabled(true);
        std::vector<float> errors;
        for (int step = 0; step < 60; ++step)
        {
            Check(ragdoll.UpdateDriveTargets(target, 1.0f / 60, error), "Update acceleration target");
            world.Step();
            Check(ragdoll.IsFinite(), "Acceleration drive remains finite");
            errors.push_back(ragdoll.GetMaxDriveError());
            if (step == 0)
            {
                const float velocityBound = maxTorque / childBody->getMassSpaceInertiaTensor().x / 60.0f;
                Check(std::abs(childBody->getAngularVelocity().x) <= velocityBound * 1.02f + 1e-5f,
                    "Acceleration mode keeps its torque limit in Nm");
            }
        }
        PARS::PhysicsAsset changed = asset;
        changed.constraints[0].drives[0].naturalFrequency = 8.0f;
        changed.constraints[0].drives[0].dampingRatio = .7f;
        const physx::PxTransform before = childBody->getGlobalPose();
        const physx::PxVec3 velocity = childBody->getAngularVelocity();
        Check(ragdoll.ApplyDriveSettings(changed, error) &&
            (childBody->getGlobalPose().p - before.p).magnitude() < 1e-7f &&
            std::abs(childBody->getGlobalPose().q.dot(before.q)) > .999999f &&
            (childBody->getAngularVelocity() - velocity).magnitude() < 1e-7f,
            "Live frequency and ratio edits preserve the physical state");
        const Math::Matrix4 beforeBackendSwitch = ragdoll.GetBoneWorld(1);
        PARS::PhysicsAsset forceAsset = changed;
        for (PARS::PhysicsAngularDrive& drive : forceAsset.constraints[0].drives)
        {
            drive.useAcceleration = false;
            drive.stiffness = 100;
            drive.damping = 10;
        }
        Check(ragdoll.ApplyDriveSettings(forceAsset, error) && !ragdoll.UsesArticulation() &&
            Difference(Quaternion(beforeBackendSwitch), Quaternion(ragdoll.GetBoneWorld(1))) < .001f,
            "Live switch to legacy D6 preserves pose");
        Check(ragdoll.ApplyDriveSettings(changed, error) && ragdoll.UsesArticulation() &&
            world.GetDynamicBodyCount() == 2 && world.GetConstraintCount() == 1,
            "Live switch back to articulation does not duplicate objects");
        ragdoll.Destroy();
        Check(world.GetConstraintCount() == 0 && world.GetDynamicBodyCount() == 0 && world.GetErrorCount() == 0,
            "Acceleration drive releases all bodies and constraints without errors");
        return errors;
    }

    void TestAccelerationDrives()
    {
        for (bool slerp : {false, true})
        {
            const std::vector<float> reference = SampleAccelerationResponse(1.0f, .1f, slerp, 10000);
            const std::vector<float> heavy = SampleAccelerationResponse(8.0f, .1f, slerp, 10000);
            const std::vector<float> larger = SampleAccelerationResponse(1.0f, .4f, slerp, 10000);
            float difference = 0;
            for (size_t i = 0; i < reference.size(); ++i)
            {
                difference = (std::max)(difference, std::abs(reference[i] - heavy[i]));
                difference = (std::max)(difference, std::abs(reference[i] - larger[i]));
            }
            std::printf("acceleration %s response difference=%.6f final error=%.6f\n",
                slerp ? "SLERP" : "twist", difference, reference.back());
            Check(difference < .003f && reference.back() < .005f,
                "Same frequency and ratio produce matching response for different masses and shape inertias");
            const std::vector<float> limited = SampleAccelerationResponse(1.0f, .4f, slerp, .001f);
            Check(limited.back() > .4f, "Torque capacity still limits an acceleration drive");
        }
        const std::vector<float> rotated = SampleAccelerationResponse(1.0f, .1f, true, 10000, true);
        std::printf("rotated articulation frame error=%.6f\n", rotated.back());
        Check(rotated.back() < .005f, "Articulation drive target respects rotated parent/child joint frames");
        std::puts("PASS: acceleration drives normalize inertia, preserve torque caps and support live response edits");
    }

    void TestArticulatedArm()
    {
        PhysicsWorld world;
        Check(world.Initialize(false), "Initialize articulated arm world");
        physx::PxRigidStatic* floor = world.CreateStaticBox(PxTransform(PxVec3(0, -5, 0)), PxVec3(10, .1f, 10), "floor");
        PhysicsBody torso;
        torso.bone = "torso";
        torso.shape = PhysicsShapeType::Sphere;
        torso.radius = .12f;
        torso.mass = 25;
        PhysicsBody upper;
        upper.bone = "upper";
        upper.shape = PhysicsShapeType::Capsule;
        upper.radius = .045f;
        upper.halfLength = .21f;
        upper.mass = 2;
        XMStoreFloat4(&upper.rotation, Quaternion(Vector3(kZUnitVector), XM_PIDIV2));
        PARS::PhysicsBody lower = upper;
        lower.bone = "lower";
        lower.halfLength = .16f;
        lower.mass = 1.3f;
        PARS::PhysicsBody hand = torso;
        hand.bone = "hand";
        hand.radius = .055f;
        hand.mass = .5f;
        // PA 배열과 내부 링크 순서를 다르게 만들어 캐시의 DOF 매핑도 함께 검증한다.
        PhysicsAsset asset;
        asset.bodies = {hand, torso, lower, upper};
        const std::vector<std::string> names{"torso", "upper", "lower", "hand"};
        const std::vector<Matrix4> initial{Pose(Vector3(0, 3, 0)), Pose(Vector3(.3f, 2.75f, 0)),
            Pose(Vector3(.3f, 2.3f, 0)), Pose(Vector3(.3f, 2.05f, 0))};
        const std::function<void(const char*, const char*, Math::Vector3)> addJoint = [&](const char* parent, const char* child, Vector3 anchor) -> void
        {
            PhysicsConstraint joint;
            joint.parentBone = parent;
            joint.childBone = child;
            const std::ptrdiff_t parentNode = std::find(names.begin(), names.end(), parent) - names.begin();
            const std::ptrdiff_t childNode = std::find(names.begin(), names.end(), child) - names.begin();
            joint.SetWorldFrame(initial[parentNode] * asset.bodies[asset.FindBody(parent)].GetLocalTransform(),
                initial[childNode] * asset.bodies[asset.FindBody(child)].GetLocalTransform(), Pose(anchor));
            joint.twist = joint.swingY = joint.swingZ = PhysicsJointMotion::Free;
            asset.constraints.push_back(joint);
        };
        addJoint("lower", "hand", Vector3(.3f, 2.1f, 0));
        addJoint("torso", "upper", Vector3(.3f, 3, 0));
        addJoint("upper", "lower", Vector3(.3f, 2.5f, 0));
        ConfigureDefaultDrives(asset);
        Ragdoll ragdoll;
        std::string error;
        Check(ragdoll.Create(world, asset, names, initial, Vector3(kZero), error, false), "Create animated arm PA");
        int owner = 0;
        ragdoll.SetQueryOwner(&owner);
        Check(ragdoll.SetSimulating(true, Vector3(kZero), error) && ragdoll.UsesArticulation(),
            "Animation enters connected-body simulation");
        Check(ragdoll.SetRootSupported(true, error), "Support dynamic torso");
        ragdoll.SetDrivesEnabled(true);
        const std::function<std::vector<Math::Matrix4>(float, float)> target = [&](float yaw, float raise) -> std::vector<Math::Matrix4>
        {
            std::vector<Math::Matrix4> result = initial;
            const Matrix4 turn = initial[0] * Pose(Vector3(kZero), Quaternion(Vector3(kYUnitVector), yaw)) * Invert(initial[0]);
            const Matrix4 shoulder = Pose(Vector3(.3f, 3, 0));
            const Matrix4 lift = shoulder * Pose(Vector3(kZero), Quaternion(Vector3(kZUnitVector), raise)) * Invert(shoulder);
            result[0] = turn * initial[0];
            for (size_t i = 1; i < result.size(); ++i)
            {
                result[i] = turn * lift * initial[i];
            }
            return result;
        };
        // 팔 전체를 수평으로 들어 손까지의 지렛팔과 중력 하중을 실제로 만든다.
        const std::vector<Math::Matrix4> horizontal = target(0, XM_PIDIV2);
        Check(ragdoll.UpdateDriveTargets(horizontal, 0, error), "Set horizontal arm target");
        for (int step = 0; step < 240; ++step)
        {
            Check(ragdoll.UpdateDriveTargets(horizontal, 1.0f / 60, error), "Update horizontal arm target");
            world.Step();
        }
        const float holdError = ragdoll.GetMaxDriveError();
        std::printf("articulated arm omega=16 horizontal error=%f\n", holdError);
        Check(holdError < .04f && ragdoll.GetMaxAnchorError() < .0001f,
            "Whole arm holds against gravity at frequency 16 with connected anchors");
        for (int step = 0; step < 180; ++step)
        {
            Check(ragdoll.UpdateDriveTargets(initial, 1.0f / 60, error), "Return to hanging idle arm");
            world.Step();
        }
        float turnError = 0;
        for (int step = 0; step < 360; ++step)
        {
            const float time = step / 60.0f;
            // 정지, 좌우 회전, 정지 구간을 같은 제어기로 처리한다.
            const float phase = PxClamp((time - 1.0f) / 3.0f, 0.0f, 1.0f);
            const float yaw = XM_PI * std::sin(phase * XM_PI) * std::sin(phase * XM_PI);
            Check(ragdoll.UpdateDriveTargets(target(yaw, 0), 1.0f / 60, error), "Update idle turn target");
            world.Step();
            Check(ragdoll.IsFinite(), "Turning articulated arm stays finite");
            turnError = (std::max)(turnError, ragdoll.GetMaxDriveError());
        }
        std::printf("articulated arm omega=16 turn error=%f rest error=%f\n", turnError, ragdoll.GetMaxDriveError());
        Check(turnError < .25f && ragdoll.GetMaxDriveError() < .04f,
            "Idle arm follows torso yaw and settles without increasing natural frequency");
        PxArticulationReducedCoordinate* articulation = nullptr;
        Check(floor->getScene()->getArticulations(&articulation, 1) == 1, "One articulation owns the arm");
        PxArticulationLink* links[4]{};
        articulation->getLinks(links, 4);
        for (const physx::PxArticulationLink* link : links)
        {
            Check(link->userData == &owner, "Actor owner survives animation-to-articulation transition");
        }
        physx::PxArticulationCache* cache = articulation->createCache();
        ragdoll.SetDrivesEnabled(false);
        articulation->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eFORCE);
        for (unsigned i = 0; i < articulation->getDofs(); ++i)
        {
            Check(cache->jointForce[i] == 0, "Passive transition clears persistent compensation torques");
        }
        cache->release();
        Check(ragdoll.SetRootSupported(false, error), "Release the torso support");
        const Math::Matrix4 before = ragdoll.GetBoneWorld(1);
        for (int step = 0; step < 30; ++step)
        {
            world.Step();
        }
        Check(float(ragdoll.GetBoneWorld(1).GetW().GetY()) < float(before.GetW().GetY()) - .5f,
            "Unsupported passive articulation falls under gravity");
        Check(ragdoll.SetSimulating(false, Vector3(kZero), error) && ragdoll.GetKinematicBodyCount() == 4,
            "Articulation returns to editable animation bodies");
        Check(ragdoll.SetSimulating(true, Vector3(kZero), error) && ragdoll.UsesArticulation(),
            "Articulation can be recreated after returning to animation");
        ragdoll.Destroy();
        Check(world.GetErrorCount() == 0 && world.GetDynamicBodyCount() == 0 && world.GetConstraintCount() == 0,
            "Articulated arm lifecycle leaves no actors, joints or SDK errors");
        std::puts("PASS: articulated arm gravity, idle turning, ownership and passive/animation lifecycle");
    }

    std::vector<float> SamplePelvisInertiaResponse(float massScale, float sizeScale, Vector3 axis)
    {
        PhysicsWorld world;
        Check(world.Initialize(false), "Initialize pelvis inertia world");
        physx::PxRigidStatic* floor = world.CreateStaticBox(PxTransform(PxVec3(0, -10, 0)), PxVec3(1), "floor");
        PhysicsAsset asset;
        PhysicsBody pelvis;
        pelvis.bone = "pelvis";
        pelvis.shape = PhysicsShapeType::Box;
        pelvis.halfExtents = XMFLOAT3(.12f * sizeScale, .24f * sizeScale, .08f * sizeScale);
        pelvis.mass = 4.0f * massScale;
        PhysicsBody child = pelvis;
        child.bone = "child";
        child.mass = 2.0f * massScale;
        asset.bodies = {pelvis, child};
        PhysicsConstraint joint;
        joint.parentBone = pelvis.bone;
        joint.childBone = child.bone;
        joint.twist = joint.swingY = joint.swingZ = PhysicsJointMotion::Locked;
        asset.constraints.push_back(joint);
        ConfigureDefaultDrives(asset);
        // 중력/접촉/지레팔 효과를 분리하고 질량과 축별 형상 관성에 대한 응답만 비교한다.
        const Math::Matrix4 initial = Pose(Vector3(0, 3, 0));
        const std::vector<std::string> names{pelvis.bone, child.bone};
        Ragdoll ragdoll;
        std::string error;
        Check(ragdoll.Create(world, asset, names, {initial, initial}, Vector3(kZero), error),
            "Create articulated pelvis inertia fixture");
        PxArticulationReducedCoordinate* articulation = nullptr;
        Check(floor->getScene()->getArticulations(&articulation, 1) == 1, "Find pelvis articulation");
        PxArticulationLink* links[2]{};
        Check(articulation->getLinks(links, 2) == 2, "Find pelvis inertia links");
        for (physx::PxArticulationLink* link : links)
        {
            link->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, true);
            link->setAngularDamping(0);
            link->setLinearDamping(0);
        }
        ragdoll.SetDrivesEnabled(true);
        Check(ragdoll.SetRootSupported(true, error), "Enable articulated pelvis support");
        const Math::Matrix4 target = Pose(Vector3(0, 3, 0), Quaternion(axis, .4f));
        Check(ragdoll.UpdateDriveTargets({target, target}, 0, error), "Set pelvis target without target acceleration spike");
        std::vector<float> errors;
        for (int frame = 0; frame < 120; ++frame)
        {
            Check(ragdoll.UpdateDriveTargets({target, target}, 1.0f / 60.0f, error), "Update inertia-based pelvis control");
            world.Step();
            Check(ragdoll.IsFinite() && ragdoll.GetKinematicBodyCount() == 0, "Pelvis control stays finite and dynamic");
            errors.push_back(ragdoll.GetRootRotationError());
        }
        const physx::PxTransform pose = articulation->getRootGlobalPose();
        const physx::PxVec3 angular = articulation->getRootAngularVelocity();
        Check(ragdoll.SetRootSupported(false, error), "Release inertia-based pelvis control");
        Check((pose.p - articulation->getRootGlobalPose().p).magnitude() < 1e-7f &&
            std::abs(pose.q.dot(articulation->getRootGlobalPose().q)) > .999999f &&
            (angular - articulation->getRootAngularVelocity()).magnitude() < 1e-7f,
            "Releasing pelvis support preserves pose and angular velocity");
        links[0]->addTorque(PxVec3(0, .5f, 0), PxForceMode::eIMPULSE);
        world.Step();
        const float releasedSpeed = articulation->getRootAngularVelocity().magnitude();
        for (int frame = 0; frame < 30; ++frame)
        {
            Check(ragdoll.UpdateDriveTargets({target, target}, 1.0f / 60.0f, error), "Update unsupported articulation");
            world.Step();
        }
        Check(releasedSpeed > .001f && articulation->getRootAngularVelocity().magnitude() > releasedSpeed * .9f,
            "Unsupported pelvis does not receive a hidden restoring torque");
        ragdoll.Destroy();
        Check(world.GetErrorCount() == 0 && world.GetDynamicBodyCount() == 0 && world.GetConstraintCount() == 0,
            "Pelvis inertia fixture releases all physics objects");
        return errors;
    }

    void TestPelvisInertiaResponse()
    {
        std::vector<float> reference;
        float maximumDifference = 0;
        for (const Math::Vector3 axis : {Vector3(kXUnitVector), Vector3(kYUnitVector), Vector3(kZUnitVector)})
        {
            for (const physx::PxVec2 scales : {PxVec2(1, 1), PxVec2(8, 1), PxVec2(1, 3)})
            {
                const std::vector<float> response = SamplePelvisInertiaResponse(scales.x, scales.y, axis);
                if (reference.empty())
                {
                    reference = response;
                }
                for (size_t frame = 0; frame < response.size(); ++frame)
                {
                    maximumDifference = (std::max)(maximumDifference, std::abs(reference[frame] - response[frame]));
                }
                Check(response.back() < .005f, "Inertia-based pelvis converges to the stationary target");
            }
        }
        std::printf("pelvis mass/shape/axis response difference=%.6f rad\n", maximumDifference);
        Check(maximumDifference < .003f, "Same pelvis frequency and damping ratio normalize mass and axis inertia");
        std::puts("PASS: articulated pelvis inertia response and support release");
    }

    void TestWeightedPelvisSupport()
    {
        for (bool articulated : {false, true})
        {
            constexpr size_t noPoseStiffness = 5;
            constexpr std::array<float, 6> supportWeights{1.0f, .5f, 0.0f, 1.0f, 1.0f, 1.0f};
            constexpr std::array<float, 6> rotationScales{1.0f, 1.0f, 1.0f, .5f, 0.0f, 1.0f};
            std::array<float, supportWeights.size()> verticalSpeed{};
            std::array<float, supportWeights.size()> angularSpeed{};
            for (size_t trial = 0; trial < supportWeights.size(); ++trial)
            {
                PhysicsWorld world;
                Check(world.Initialize(false), "Initialize weighted support fixture");
                physx::PxRigidStatic* floor = world.CreateStaticBox(PxTransform(PxVec3(0, -10, 0)), PxVec3(1), "fixture");
                PhysicsBody pelvis;
                pelvis.bone = "pelvis";
                pelvis.shape = PhysicsShapeType::Box;
                pelvis.halfExtents = XMFLOAT3(.12f, .24f, .08f);
                pelvis.mass = 4;
                PhysicsAsset asset;
                asset.bodies.push_back(pelvis);
                std::vector<std::string> names{"pelvis"};
                std::vector<Matrix4> initial{Pose(Vector3(0, 3, 0))};
                if (articulated)
                {
                    PARS::PhysicsBody child = pelvis;
                    child.bone = "child";
                    asset.bodies.push_back(child);
                    names.push_back("child");
                    initial.push_back(initial[0]);
                    PhysicsConstraint joint;
                    joint.parentBone = "pelvis";
                    joint.childBone = "child";
                    joint.twist = joint.swingY = joint.swingZ = PhysicsJointMotion::Locked;
                    asset.constraints.push_back(joint);
                    ConfigureDefaultDrives(asset);
                }
                Ragdoll ragdoll;
                std::string error;
                Check(ragdoll.Create(world, asset, names, initial, Vector3(kZero), error), "Create weighted support bodies");
                ragdoll.SetCollisionEnabled(false);
                ragdoll.SetDrivesEnabled(true);
                PxRigidBody* root = nullptr;
                if (articulated)
                {
                    PxArticulationReducedCoordinate* articulation = nullptr;
                    floor->getScene()->getArticulations(&articulation, 1);
                    PxArticulationLink* links[2]{};
                    articulation->getLinks(links, 2);
                    root = links[0];
                    for (physx::PxArticulationLink* link : links)
                    {
                        link->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, true);
                    }
                }
                else
                {
                    PxActor* actor = nullptr;
                    floor->getScene()->getActors(PxActorTypeFlag::eRIGID_DYNAMIC, &actor, 1);
                    root = actor->is<PxRigidDynamic>();
                    root->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, true);
                }
                const float weight = supportWeights[trial];
                Check(ragdoll.SetRootSupport(weight, false, error), "Configure Y/rotation support weight");
                Check(ragdoll.SetPelvisRotationSupportScale(rotationScales[trial]) &&
                    ragdoll.IsRootAxisSupported(3) == (weight > 0 && rotationScales[trial] > 0),
                    "Pelvis rotation can be released independently of vertical support");
                Check(!ragdoll.IsRootAxisSupported(0) && !ragdoll.IsRootAxisSupported(2) &&
                        ragdoll.IsRootAxisSupported(1) == (weight > 0) && ragdoll.GetRootSupportWeight() == weight,
                    "Horizontal axes remain free at every automatic support weight");
                std::vector<Matrix4> target(initial.size(), Pose(Vector3(10, 3.3f, -10), Quaternion(Vector3(kXUnitVector), .4f)));
                Check(ragdoll.UpdateDriveTargets(target, 0, error) &&
                        (root->getGlobalPose().p - PxVec3(0, 3, 0)).magnitude() < 1e-7f,
                    "Weighted support does not teleport the root to its target");
                ragdoll.SetPoseStiffnessEnabled(trial != noPoseStiffness);
                Check(ragdoll.UpdateDriveTargets(target, 1.0f / 60, error), "Update weighted support target");
                world.Step();
                verticalSpeed[trial] = root->getLinearVelocity().y;
                angularSpeed[trial] = root->getAngularVelocity().magnitude();
                Check(PxAbs(root->getLinearVelocity().x) < 1e-5f && PxAbs(root->getLinearVelocity().z) < 1e-5f,
                    "Distant X/Z targets produce no horizontal restoring force");
                const physx::PxTransform pose = root->getGlobalPose();
                const physx::PxVec3 velocity = root->getLinearVelocity();
                Check(ragdoll.SetRootSupport(0, false, error) && ragdoll.AreDrivesEnabled() &&
                        (root->getGlobalPose().p - pose.p).magnitude() < 1e-7f &&
                        (root->getLinearVelocity() - velocity).magnitude() < 1e-7f,
                    "Full release preserves physical motion and ordinary joint drive enablement");
                Check(!ragdoll.SetRootSupport(-.1f, false, error) && !ragdoll.IsRootSupported(),
                    "Invalid weight cannot silently re-enable support");
                Check(ragdoll.SetPelvisRotationSupportScale(1.0f) && ragdoll.SetRootSupported(true, error) && ragdoll.IsRootAxisSupported(0) &&
                        ragdoll.IsRootAxisSupported(2) && ragdoll.GetRootSupportWeight() == 1,
                    "Explicit manual support restores all root axes");
                if (trial == 0)
                {
                    const PxU32 count = root->getNbConstraints();
                    std::vector<PxConstraint*> constraints(count);
                    root->getConstraints(constraints.data(), count);
                    const PxD6Joint* motor = nullptr;
                    for (PxConstraint* constraint : constraints)
                    {
                        PxU32 type = 0;
                        PxJoint* joint = static_cast<PxJoint*>(constraint->getExternalReference(type));
                        if (type == PxConstraintExtIDs::eJOINT && joint && joint->getName() &&
                            std::strcmp(joint->getName(), "PelvisForceTorque") == 0)
                        {
                            motor = joint->is<PxD6Joint>();
                            break;
                        }
                    }
                    Check(motor != nullptr, "Find the external pelvis motor on the root");
                    const PxD6JointDrive full = motor->getDrive(PxD6Drive::eY);
                    Check(full.stiffness > 0 && full.damping > 0 && full.forceLimit > 0, "Pelvis height support starts active");
                    ragdoll.SetPoseStiffnessEnabled(false);
                    for (PxD6Drive::Enum axis : {PxD6Drive::eX, PxD6Drive::eY, PxD6Drive::eZ})
                    {
                        const PxD6JointDrive released = motor->getDrive(axis);
                        Check(released.stiffness == 0.0f && released.damping == full.damping && released.forceLimit == full.forceLimit,
                            "The root releases positional stiffness immediately on every axis and retains damping");
                    }
                    ragdoll.SetPoseStiffnessEnabled(true);
                    for (const float scale : {.5f, 0.0f, 1.0f})
                    {
                        Check(ragdoll.SetPelvisHeightSupportScale(scale) && ragdoll.IsRootAxisSupported(1) == (scale > 0),
                            "Fade and restore the supported vertical axis");
                        const PxD6JointDrive vertical = motor->getDrive(PxD6Drive::eY);
                        Check(vertical.stiffness == full.stiffness * scale && vertical.damping == full.damping * scale &&
                            vertical.forceLimit == full.forceLimit * scale, "The Y motor gains and force limit follow the height fade");
                        Check(motor->getDrive(PxD6Drive::eX).stiffness == full.stiffness &&
                            motor->getDrive(PxD6Drive::eZ).stiffness == full.stiffness && ragdoll.IsRootAxisSupported(3),
                            "Height fading preserves horizontal and rotational support");
                    }
                }
                if (articulated)
                {
                    Check(ragdoll.SetRootSupport(1, false, error), "Configure automatic support before leg mode");
                    const PxTransform beforeLegMode = root->getGlobalPose();
                    ragdoll.SetFootDrivenSupport(true);
                    Check(ragdoll.UsesFootDrivenSupport() && !ragdoll.IsRootAxisSupported(1) &&
                        ragdoll.IsRootAxisSupported(3) &&
                        (beforeLegMode.p - root->getGlobalPose().p).magnitude() < 1e-7f,
                        "Leg support disables external Y drive, preserves rotation support and does not teleport");
                    ragdoll.SetSupportContacts({});
                    Check(ragdoll.UpdateDriveTargets(target, 0, error) &&
                        ragdoll.UpdateDriveTargets(target, 1.0f / 60, error), "Update foot-driven support targets");
                    world.Step();
                    Check(PxAbs(float(ragdoll.GetRootSupportForce().GetY())) < 1e-5f &&
                        ragdoll.GetSupportLoads().forces[0].isZero() && ragdoll.GetSupportLoads().forces[1].isZero(),
                        "No external Y force or invented foot load exists without support contacts");
                    ragdoll.SetFootDrivenSupport(false);
                    Check(ragdoll.IsRootAxisSupported(1), "Leaving leg mode restores the existing Y drive");
                }
                ragdoll.Destroy();
                Check(world.GetErrorCount() == 0, "Weighted support has no PhysX errors");
            }
            Check(verticalSpeed[0] > verticalSpeed[1] && verticalSpeed[1] > .01f && PxAbs(verticalSpeed[2]) < 1e-5f,
                "Y support gets weaker with weight and vanishes at zero");
            Check(angularSpeed[0] > angularSpeed[1] && angularSpeed[1] > .01f && angularSpeed[2] < 1e-5f,
                "Rotation support gets weaker with weight and vanishes at zero");
            Check(angularSpeed[0] > angularSpeed[3] && angularSpeed[3] > .01f && angularSpeed[4] < 1e-5f &&
                PxAbs(verticalSpeed[0] - verticalSpeed[3]) < 1e-5f && PxAbs(verticalSpeed[0] - verticalSpeed[4]) < 1e-5f,
                "Fading only pelvis rotation removes the world torque while retaining vertical support");
            Check(PxAbs(verticalSpeed[noPoseStiffness]) < 1e-5f && angularSpeed[noPoseStiffness] < 1e-5f,
                "With full support and zero Kp a static position or orientation error cannot accelerate the pelvis");
        }
        std::puts("PASS: weighted D6/articulation Y and rotation support, free X/Z and release");
    }

    void TestSupportFeedForwardHistory()
    {
        float forces[2] = {};
        for (int trial = 0; trial < 2; ++trial)
        {
            PhysicsWorld world;
            Check(world.Initialize(false), "Initialize support history fixture");
            physx::PxRigidStatic* floor = world.CreateStaticBox(PxTransform(PxVec3(0, -10, 0)), PxVec3(1), "fixture");
            PhysicsBody root;
            root.bone = "root";
            root.mass = 4;
            PhysicsBody child = root;
            child.bone = "child";
            child.mass = 2;
            PhysicsAsset asset;
            asset.bodies = {root, child};
            PhysicsConstraint joint;
            joint.parentBone = "root";
            joint.childBone = "child";
            joint.twist = joint.swingY = joint.swingZ = PhysicsJointMotion::Free;
            asset.constraints.push_back(joint);
            ConfigureDefaultDrives(asset);
            std::vector<Matrix4> target(2, Pose(Vector3(0, 3, 0)));
            Ragdoll ragdoll;
            std::string error;
            Check(ragdoll.Create(world, asset, {"root", "child"}, target, Vector3(kZero), error), "Create history articulation");
            PxArticulationReducedCoordinate* articulation = nullptr;
            floor->getScene()->getArticulations(&articulation, 1);
            PxArticulationLink* links[2]{};
            articulation->getLinks(links, 2);
            for (physx::PxArticulationLink* link : links)
            {
                link->setActorFlag(PxActorFlag::eDISABLE_GRAVITY, true);
            }
            ragdoll.SetDrivesEnabled(true);
            Check(ragdoll.SetRootSupport(1, false, error) && ragdoll.UpdateDriveTargets(target, 0, error),
                "Initialize history without acceleration");
            target[1] = Pose(Vector3(0, 3, 0), Quaternion(Vector3(kXUnitVector), .01f));
            Check(ragdoll.UpdateDriveTargets(target, 1.0f / 60, error), "Store first nonzero target velocity");
            Check(ragdoll.SetRootSupport(trial == 0 ? 1.0f : .5f, false, error), "Edit support strength between targets");
            target[1] = Pose(Vector3(0, 3, 0), Quaternion(Vector3(kXUnitVector), .03f));
            Check(ragdoll.UpdateDriveTargets(target, 1.0f / 60, error), "Differentiate the second target velocity");
            physx::PxArticulationCache* cache = articulation->createCache();
            articulation->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eFORCE);
            forces[trial] = cache->jointForce[0];
            Check(ragdoll.UpdateDriveTargets(target, 0, error) && ragdoll.UpdateDriveTargets(target, 1.0f / 60, error),
                "Replace a target without elapsed time, then take a real step");
            articulation->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eFORCE);
            for (unsigned axis = 0; axis < articulation->getDofs(); ++axis)
            {
                Check(PxAbs(cache->jointForce[axis]) < 1e-5f, "Target reset does not synthesize a braking acceleration");
            }
            ragdoll.SetRootSupported(false, error);
            articulation->copyInternalStateToCache(*cache, PxArticulationCacheFlag::eFORCE);
            for (unsigned axis = 0; axis < articulation->getDofs(); ++axis)
            {
                Check(cache->jointForce[axis] == 0, "Full release clears every joint feed-forward force");
            }
            cache->release();
            Check(world.GetErrorCount() == 0, "Target history transitions have no PhysX errors");
        }
        Check(PxAbs(forces[0]) > .001f && PxAbs(forces[1] - .5f * forces[0]) < 1e-4f,
            "Weight edits preserve target history and scale acceleration compensation exactly once");
        std::puts("PASS: support-weight history, single feed-forward scaling and target reset");
    }

    void TestDynamicPelvis()
    {
        PhysicsWorld world;
        Check(world.Initialize(false), "Initialize dynamic pelvis world");
        physx::PxRigidStatic* floor = world.CreateStaticBox(PxTransform(PxVec3(0, -1, 0)), PxVec3(20, .1f, 20), "floor");
        PhysicsAsset asset;
        PhysicsBody pelvis; pelvis.bone = "pelvis"; pelvis.mass = 6;
        pelvis.shape = PhysicsShapeType::Box; pelvis.halfExtents = XMFLOAT3(.14f, .1f, .12f);
        pelvis.offset = XMFLOAT3(.03f, -.08f, .02f);
        XMStoreFloat4(&pelvis.rotation, Quaternion(Vector3(kZUnitVector), .4f));
        asset.bodies.push_back(pelvis);
        const std::vector<std::string> names{"pelvis"};
        const Math::Matrix4 initial = Pose(Vector3(-2, 3, 1), Quaternion(Vector3(kYUnitVector), .7f));
        Ragdoll ragdoll; std::string error;
        Check(ragdoll.Create(world, asset, names, {initial}, Vector3(kZero), error) &&
            ragdoll.SetRootSupported(true, error) && ragdoll.GetKinematicBodyCount() == 0 && world.GetConstraintCount() == 1,
            "Pelvis support adds one force/torque constraint and no kinematic bodies");
        physx::PxScene* scene = floor->getScene();
        PxActor* actor = nullptr; scene->getActors(PxActorTypeFlag::eRIGID_DYNAMIC, &actor, 1);
        physx::PxRigidDynamic* body = actor->is<PxRigidDynamic>();
        // 위치 주파수 30에서 별도의 중력 보상 힘이 없으므로 평형점은 목표 + g/30²이다.
        const PxVec3 gravityOffset = scene->getGravity() / (30.0f * 30.0f);
        const Vector3 equilibriumOffset(gravityOffset.x, gravityOffset.y, gravityOffset.z);
        const std::function<float(const Math::Matrix4&)> positionErrorFromEquilibrium = [&](const Matrix4& target) -> float
        {
            return float(Length(Vector3(ragdoll.GetBoneWorld(0).GetW()) -
                Vector3(target.GetW()) - equilibriumOffset));
        };
        const std::function<void(const Math::Matrix4&)> step = [&](const Matrix4& target) -> void
        {
            Check(ragdoll.UpdateDriveTargets({target}, 1.0f / 60, error), "Update pelvis target");
            world.Step();
            Check(ragdoll.IsFinite() && ragdoll.GetKinematicBodyCount() == 0, "Pelvis remains finite and dynamic");
        };
        // A distant target must produce bounded acceleration, never a teleport.
        const physx::PxTransform before = body->getGlobalPose();
        const Math::Matrix4 distant = Pose(Vector3(10, 3, 1), Quaternion(Vector3(kYUnitVector), .7f));
        Check(ragdoll.UpdateDriveTargets({distant}, 0, error) &&
            (before.p - body->getGlobalPose().p).magnitude() < 1e-7f,
            "Setting a pelvis target does not overwrite the body pose");
        world.Step();
        Check(body->getLinearVelocity().x > .1f && body->getLinearVelocity().x <= 60.0f / 60 * 1.02f,
            "Pelvis linear acceleration obeys the finite force limit");
        for (int i = 0; i < 240; ++i) step(initial);
        Check(positionErrorFromEquilibrium(initial) < .002f && ragdoll.GetRootRotationError() < .02f,
            "Frequency-30 position support settles at the expected gravity equilibrium");
        float positionError = 0, rotationError = 0;
        Matrix4 target = initial;
        for (int i = 0; i < 360; ++i)
        {
            const float t = i / 60.0f;
            target = Pose(Vector3(-2 + .25f * std::sin(t), 3 + .12f * std::sin(t * 1.3f), 1 + .15f * std::sin(t * .8f)),
                Quaternion(Vector3(kYUnitVector), .7f + .4f * std::sin(t)) * Quaternion(Vector3(kXUnitVector), .2f * std::sin(t * 1.2f)));
            step(target);
            if (i > 60)
            {
                const Math::Matrix4 actual = ragdoll.GetBoneWorld(0);
                positionError = (std::max)(positionError, positionErrorFromEquilibrium(target));
                rotationError = (std::max)(rotationError, Difference(Quaternion(actual), Quaternion(target)));
            }
        }
        std::printf("dynamic pelvis moving error relative to gravity equilibrium=%.6f m / %.6f rad\n", positionError, rotationError);
        Check(positionError < .04f && rotationError < .04f, "Pelvis tracks moving gravity equilibrium and rotation including PA offset/rotation");
        for (int i = 0; i < 120; ++i) step(target);
        body->addForce(PxVec3(2, 1, 0), PxForceMode::eVELOCITY_CHANGE);
        body->addTorque(PxVec3(0, 3, 1), PxForceMode::eVELOCITY_CHANGE);
        float pushedPosition = 0, pushedRotation = 0;
        for (int i = 0; i < 180; ++i)
        {
            step(target);
            pushedPosition = (std::max)(pushedPosition, positionErrorFromEquilibrium(target));
            pushedRotation = (std::max)(pushedRotation, ragdoll.GetRootRotationError());
        }
        Check(pushedPosition > .02f && pushedRotation > .005f &&
            positionErrorFromEquilibrium(target) < .002f && ragdoll.GetRootRotationError() < .02f,
            "Impulses displace and rotate the pelvis, then the drives recover to gravity equilibrium");
        // Block the target with a wall: finite motors must yield to contact.
        physx::PxRigidStatic* wall = world.CreateStaticBox(PxTransform(PxVec3(-1, 3, 1)), PxVec3(.1f, 2, 2), "pelvis wall");
        const Math::Matrix4 blocked = Pose(Vector3(0, 3, 1));
        for (int i = 0; i < 240; ++i) step(blocked);
        Check(body->getGlobalPose().p.x < -1.15f && ragdoll.GetRootPositionError() > 1,
            "Supported dynamic pelvis is blocked by a static wall instead of following through it");
        const physx::PxTransform releasePose = body->getGlobalPose();
        const physx::PxVec3 linear = body->getLinearVelocity();
        const physx::PxVec3 angular = body->getAngularVelocity();
        Check(ragdoll.SetRootSupported(false, error) && world.GetConstraintCount() == 0 &&
            (releasePose.p - body->getGlobalPose().p).magnitude() < 1e-7f &&
            (linear - body->getLinearVelocity()).magnitude() < 1e-7f &&
            (angular - body->getAngularVelocity()).magnitude() < 1e-7f,
            "Removing pelvis support preserves state and releases its world constraint");
        for (int i = 0; i < 30; ++i) world.Step();
        Check(body->getGlobalPose().p.y < releasePose.p.y - .2f, "Unsupported pelvis falls under gravity");
        Check(ragdoll.SetRootSupported(true, error) && ragdoll.SetRootSupported(true, error) && world.GetConstraintCount() == 1,
            "Repeated enable does not duplicate pelvis support");
        Ragdoll swapped; ragdoll.Swap(swapped);
        Check(!ragdoll.IsActive() && swapped.IsRootSupported(), "Swap transfers support ownership");
        swapped.Destroy();
        Check(world.GetConstraintCount() == 0 && world.GetDynamicBodyCount() == 0 && world.GetErrorCount() == 0,
            "Destroying supported ragdoll releases all PhysX objects without errors");
        wall->release();
        std::puts("PASS: dynamic pelvis force limits, animated targets, impacts, blocked contact and support lifecycle");
    }
}

void RunPelvisDriveTests()
{
    TestWeightedPelvisSupport();
    TestSupportFeedForwardHistory();
    TestPelvisInertiaResponse();
    TestDynamicPelvis();
}

void RunActiveRagdollTests()
{
    TestArticulationSelfCollision();
    PhysicsAsset asset;
    PhysicsBody root; root.bone = "root"; root.shape = PhysicsShapeType::Sphere; root.radius = .08f;
    PhysicsBody child = root; child.bone = "child"; child.mass = 1.5f;
    child.offset = XMFLOAT3(.02f, -.1f, .03f);
    XMStoreFloat4(&child.rotation, Quaternion(Vector3(kZUnitVector), .3f));
    asset.bodies = {root, child};
    const std::vector<std::string> names{"root", "child"};
    const std::vector<Matrix4> initial{Pose(Vector3(0, 3, 0)), Pose(Vector3(0, 2.5f, 0))};
    PhysicsConstraint hinge; hinge.parentBone = "root"; hinge.childBone = "child";
    hinge.SetWorldFrame(initial[0], initial[1] * child.GetLocalTransform(), initial[0]);
    hinge.swingY = hinge.swingZ = PhysicsJointMotion::Locked;
    hinge.twistMin = -.9f; hinge.twistMax = .9f;
    hinge.drives[0] = PhysicsAngularDrive{};
    hinge.drives[0].enabled = true;
    hinge.drives[0].stiffness = 720;
    hinge.drives[0].damping = 18;
    hinge.drives[0].maxTorque = 25;
    asset.constraints.push_back(hinge);
    const std::function<std::vector<Math::Matrix4>(float)> target = [&](float angle) -> std::vector<Math::Matrix4>
    {
        std::vector<Math::Matrix4> result = initial;
        result[1] = initial[0] * Pose(Vector3(kZero), Quaternion(Vector3(kXUnitVector), angle)) * Invert(initial[0]) * initial[1];
        return result;
    };
    const std::vector<Math::Matrix4> desired = target(.65f);
    const Math::Quaternion goal = EvaluateJointDriveTarget(hinge, desired[0], desired[1] * child.GetLocalTransform());
    Check(Difference(goal, Quaternion(Vector3(kXUnitVector), .65f)) < .001f, "Drive conversion includes body offsets and both joint frames");
    const Matrix4 global = Pose(Vector3(-2, 1, 4), Quaternion(Vector3(kYUnitVector), .9f));
    Check(Difference(goal, EvaluateJointDriveTarget(hinge, global * desired[0], global * desired[1] * child.GetLocalTransform())) < .001f,
        "Joint drive target is invariant under actor world translation and rotation");
    std::vector<Math::Matrix4> excessive = target(1.5f);
    Check(Difference(EvaluateJointDriveTarget(hinge, excessive[0], excessive[1] * child.GetLocalTransform()), Quaternion(Vector3(kXUnitVector), .9f)) < .001f,
        "Hinge target respects asymmetric twist endpoints");
    PhysicsConstraint cone;
    cone.twist = PhysicsJointMotion::Locked;
    cone.swingYLimit = .45f;
    cone.swingZMin = -.7f;
    cone.swingZMax = .7f;
    const Math::Quaternion diagonal = EvaluateJointDriveTarget(cone, Matrix4(kIdentity), Pose(Vector3(kZero), Quaternion(Normalize(Vector3(0, 1, 1)), 1.5f)));
    XMFLOAT4 q; XMStoreFloat4(&q, diagonal);
    const float y = 4 * std::atan2(q.y, 1 + q.w), z = 4 * std::atan2(q.z, 1 + q.w);
    Check(y * y / (.45f * .45f) + z * z / (.7f * .7f) <= 1.0001f && std::abs(q.x) < .0001f,
        "Diagonal target is projected into actual swing ellipse, with locked twist removed");

    PhysicsWorld world;
    Check(world.Initialize(false), "Initialize active ragdoll test world");
    physx::PxRigidStatic* floor = world.CreateStaticBox(PxTransform(PxVec3(0, -1, 0)), PxVec3(10, .1f, 10), "floor");
    Ragdoll ragdoll; std::string error;
    Check(ragdoll.Create(world, asset, names, initial, Vector3(kZero), error), "Create dynamic twist hinge");
    Check(ragdoll.SetRootSupported(true, error) && ragdoll.GetKinematicBodyCount() == 0, "Support dynamic parent independently of drive mode");
    Check(ragdoll.UpdateDriveTargets(desired, 0, error), "Prepare stationary drive target");
    ragdoll.SetDrivesEnabled(true);
    Check(ragdoll.GetDrivenJointCount() == 1, "Locked swings allow twist-only D6 drive");
    PARS::PhysicsAsset incompatible = asset;
    incompatible.constraints[0].swingY = incompatible.constraints[0].swingZ = PhysicsJointMotion::Limited;
    incompatible.constraints[0].useSlerpDrive = true;
    Check(!ragdoll.ApplyDriveSettings(incompatible, error) && ragdoll.GetDrivenJointCount() == 1,
        "Runtime drive edits reject SLERP on live locked axes without changing the hinge");
    for (int i = 0; i < 180; ++i) { ragdoll.UpdateDriveTargets(desired, 1.0f / 60, error); world.Step(); }
    const float heldError = ragdoll.GetMaxDriveError();
    std::printf("active hinge settled error=%.6f rad gap=%.6f limit=%.6f\n", heldError, ragdoll.GetMaxAnchorError(), ragdoll.GetMaxAngularError());
    Check(heldError < .08f && ragdoll.GetMaxAnchorError() < .005f, "PD hinge reaches static target against gravity");
    ragdoll.AddVelocity(Vector3(0, 0, 2));
    float peakError = 0;
    for (int i = 0; i < 180; ++i)
    {
        ragdoll.UpdateDriveTargets(desired, 1.0f / 60, error); world.Step();
        peakError = (std::max)(peakError, ragdoll.GetMaxDriveError());
    }
    Check(peakError > heldError + .02f && ragdoll.GetMaxDriveError() < .08f, "Physical impulse disturbs hinge and PD restores target");
    PxActor* actors[2]; floor->getScene()->getActors(PxActorTypeFlag::eRIGID_DYNAMIC, actors, 2);
    physx::PxRigidDynamic* moving = actors[0]->is<PxRigidDynamic>();
    if (std::strcmp(moving->getName(), "child") != 0) moving = actors[1]->is<PxRigidDynamic>();
    const physx::PxTransform pose = moving->getGlobalPose();
    const physx::PxVec3 velocity = moving->getLinearVelocity();
    const physx::PxVec3 angular = moving->getAngularVelocity();
    ragdoll.SetDrivesEnabled(false); ragdoll.SetDrivesEnabled(true);
    Check((pose.p - moving->getGlobalPose().p).magnitude() < 1e-7f &&
        (velocity - moving->getLinearVelocity()).magnitude() < 1e-7f && (angular - moving->getAngularVelocity()).magnitude() < 1e-7f,
        "Drive mode switches preserve physical pose and both velocities");
    PARS::PhysicsAsset weak = asset;
    weak.constraints[0].drives[0].maxTorque = .01f;
    Check(ragdoll.ApplyDriveSettings(weak, error), "Apply lower torque limit without recreating objects");
    float weakPeak = 0;
    for (int i = 0; i < 180; ++i) { ragdoll.UpdateDriveTargets(desired, 1.0f / 60, error); world.Step(); weakPeak = (std::max)(weakPeak, ragdoll.GetMaxDriveError()); }
    Check(weakPeak > .25f, "Low torque cannot hold limb against gravity throughout the interval");
    Check(ragdoll.ApplyDriveSettings(asset, error), "Restore torque limit");
    for (int i = 0; i < 180; ++i) { ragdoll.UpdateDriveTargets(desired, 1.0f / 60, error); world.Step(); }
    Check(ragdoll.GetMaxDriveError() < .08f, "Restored torque wakes and recovers the limb");
    float movingError = 0;
    for (int i = 0; i < 240; ++i)
    {
        const std::vector<Math::Matrix4> movingTarget = target(.4f * std::sin(i / 60.0f));
        ragdoll.UpdateDriveTargets(movingTarget, 1.0f / 60, error); world.Step();
        if (i > 60) movingError = (std::max)(movingError, ragdoll.GetMaxDriveError());
    }
    std::printf("moving hinge peak error=%f\n", movingError);
    Check(movingError < .12f && ragdoll.GetMaxAngularError() < .02f, "Moving target tracks without unlocking hinge swings");
    std::vector<Math::Matrix4> traveling = target(.2f);
    const Math::Matrix4 rootMotion = Pose(Vector3(.02f, .01f, -.01f), Quaternion(Vector3(kYUnitVector), .015f));
    for (Math::Matrix4& bone : traveling)
    {
        bone = rootMotion * bone;
    }
    Check(ragdoll.UpdateDriveTargets(traveling, 1.0f / 60, error), "Move supported root before release");
    world.Step();
    physx::PxRigidDynamic* supported = actors[0]->is<PxRigidDynamic>();
    if (std::strcmp(supported->getName(), "root") != 0) supported = actors[1]->is<PxRigidDynamic>();
    const physx::PxTransform rootPose = supported->getGlobalPose();
    const physx::PxVec3 rootLinear = supported->getLinearVelocity();
    const physx::PxVec3 rootAngular = supported->getAngularVelocity();
    Check(rootLinear.magnitude() > .01f && rootAngular.magnitude() > .01f, "Supported dynamic root responds to moving position and rotation targets");
    ragdoll.SetDrivesEnabled(false);
    Check(ragdoll.GetDrivenJointCount() == 0 && ragdoll.IsRootSupported(), "Disabling angular drives alone preserves independent support");
    Check(ragdoll.SetRootSupported(false, error) && ragdoll.GetKinematicBodyCount() == 0, "Release support into full dynamics");
    Check((rootPose.p - supported->getGlobalPose().p).magnitude() < 1e-7f &&
        std::abs(rootPose.q.dot(supported->getGlobalPose().q)) > .99999f &&
        (rootLinear - supported->getLinearVelocity()).magnitude() < 1e-7f &&
        (rootAngular - supported->getAngularVelocity()).magnitude() < 1e-7f,
        "Releasing support preserves the pelvis pose and both animated velocities");
    world.Step(); ragdoll.Destroy();
    // Exercise the separate SLERP solver path with simultaneous XYZ rotation.
    PARS::PhysicsAsset ball = asset;
    PARS::PhysicsConstraint& ballJoint = ball.constraints[0];
    ballJoint.useSlerpDrive = true;
    ballJoint.swingY = ballJoint.swingZ = PhysicsJointMotion::Limited;
    ballJoint.swingYLimit = 1.2f;
    ballJoint.swingZMin = -1.2f;
    ballJoint.swingZMax = 1.2f;
    ballJoint.drives[0] = PhysicsAngularDrive{};
    ballJoint.drives[0].enabled = true;
    ballJoint.drives[0].stiffness = 720;
    ballJoint.drives[0].damping = 18;
    ballJoint.drives[0].maxTorque = 25;
    Check(ragdoll.Create(world, ball, names, initial, Vector3(kZero), error) && ragdoll.SetRootSupported(true, error),
        "Create supported three-axis SLERP joint");
    ragdoll.SetDrivesEnabled(true);
    float ballError = 0;
    // The cone and its enclosing solver pyramid must not produce a second,
    // metre-sized overlay that ignores the requested joint visualization scale.
    physx::PxScene* scene = floor->getScene();
    scene->setVisualizationParameter(PxVisualizationParameter::eSCALE, 1.0f);
    scene->setVisualizationParameter(PxVisualizationParameter::eJOINT_LIMITS, .04f);
    world.Step();
    const physx::PxRenderBuffer& visualization = scene->getRenderBuffer();
    Check(visualization.getNbLines() > 0, "D6 angular limit visualization is present");
    for (PxU32 i = 0; i < visualization.getNbLines(); ++i)
    {
        const physx::PxDebugLine& line = visualization.getLines()[i];
        Check((line.pos0 - PxVec3(0, 3, 0)).magnitude() < .06f &&
            (line.pos1 - PxVec3(0, 3, 0)).magnitude() < .06f,
            "Cone plus enclosing pyramid respects joint visualization scale");
    }
    scene->setVisualizationParameter(PxVisualizationParameter::eSCALE, 0.0f);
    for (int i = 0; i < 300; ++i)
    {
        const float t = i / 60.0f;
        const Math::Quaternion rotation = Quaternion(Vector3(kZUnitVector), .35f * std::sin(t * 1.3f)) *
            Quaternion(Vector3(kYUnitVector), .3f * std::cos(t)) * Quaternion(Vector3(kXUnitVector), .4f * std::sin(t));
        std::vector<Math::Matrix4> sample = initial;
        sample[1] = initial[0] * Pose(Vector3(kZero), rotation) * Invert(initial[0]) * initial[1];
        Check(ragdoll.UpdateDriveTargets(sample, 1.0f / 60, error), "Update three-axis moving target");
        world.Step();
        if (i > 60) ballError = (std::max)(ballError, ragdoll.GetMaxDriveError());
    }
    std::printf("moving SLERP peak error=%f\n", ballError);
    Check(ballError < .12f && ragdoll.GetMaxAnchorError() < .005f, "SLERP follows combined XYZ rotation with correct target velocity");
    ragdoll.Destroy();
    Check(world.GetConstraintCount() == 0 && world.GetDynamicBodyCount() == 0 && world.GetErrorCount() == 0, "No errors or leaks in active lifecycle");
    std::puts("PASS: active target frames, limit projection, PD hinge tracking, torque limits, impulse recovery and mode preservation");
    world.Shutdown();
    TestDynamicPelvis();
    TestPelvisInertiaResponse();
    TestAccelerationDrives();
    TestArticulatedArm();
}
