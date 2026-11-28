#include "PhysicsPose.h"
#include <algorithm>
#include <cmath>
#include <functional>

using namespace Math;
namespace PARS
{
    namespace
    {
        bool AxisChangedByLimit(float requested, float limited)
        {
            // 좌표 변환의 반올림 오차로 인접 축까지 제한된 것으로 표시되는 것을 막는다.
            return std::abs(requested - limited) > 1e-6f;
        }

        Matrix4 Local(const GraphNode& node)
        {
            Matrix4 result = node.xform;
            if (node.staleMatrix)
            {
                result.Set3x3(Matrix3(node.rotation) * Matrix3::MakeScale(node.scale));
            }
            return result;
        }
        bool SceneTransforms(const PhysicsSkeleton& skeleton, const std::vector<GraphNode>& pose,
            const Matrix4& component, std::vector<Matrix4>& scene)
        {
            const size_t count = pose.size();
            if (!count || skeleton.parents.size() != count || skeleton.names.size() != count || skeleton.meshNodes.size() != count)
            {
                return false;
            }
            scene.resize(count);
            for (size_t i = 0; i < count; ++i)
            {
                const int parent = skeleton.parents[i], mesh = skeleton.meshNodes[i];
                if (parent < -1 || parent >= static_cast<int>(i) || mesh < -1 || mesh >= static_cast<int>(count))
                {
                    return false;
                }
                scene[i] = pose[i].skeletonRoot ? Local(pose[i]) : (parent < 0 ? component : scene[parent]) * Local(pose[i]);
            }
            return true;
        }

        // X는 트위스트 축이다. 축 관절에서는 길이 방향이고, 힌지에서는 굽힘 회전축이다.
        // Y는 조인트 좌표계의 나머지 방향을 결정한다.
        // 임포터의 본 축 대신 해부학적 기준점을 이용해 오른손 좌표계를 구성한다.
        Matrix3 AnatomicalAxes(Vector3 x, Vector3 y)
        {
            x = Normalize(x);
            y = Normalize(y - x * Dot(x, y));
            return Matrix3(x, y, Cross(x, y));
        }

        Matrix3 HingeAxes(Vector3 segment, Vector3 hingeHint)
        {
            // 부위의 길이 방향은 유지하고 힌지 축을 그 방향에 수직으로 투영한다.
            // 가져온 팔다리가 약간 벌어진 경우도 같은 방식으로 처리한다.
            // D6의 트위스트 X축을 힌지로 사용하고, Y축은 말단 쪽 부위를 따라 각도 표시의 기준이 된다.
            const Matrix3 axes = AnatomicalAxes(segment, hingeHint);
            return Matrix3(axes.GetY(), axes.GetX(), -axes.GetZ());
        }

        struct AnatomicalCone
        {
        public:
            // 중심은 도 단위의 순수 스윙 회전 벡터이며, 오일러 각이 아니다.
            float centerY;
            float centerZ;
            float halfY;
            float halfZ;
        };

        void SetAnatomicalFrames(PhysicsConstraint& joint, const Matrix4& parentBody,
            const Matrix4& childBody, Vector3 pivot, const Matrix3& parentNeutral,
            const Matrix3& childNeutral, AnatomicalCone cone, float twistMin, float twistMax)
        {
            const Vector3 bias(0, XMConvertToRadians(cone.centerY), XMConvertToRadians(cone.centerZ));
            const float angle = Length(bias);
            const Quaternion rotation = angle > 1e-6f ? Quaternion(bias / angle, angle) : Quaternion(kIdentity);
            // 대칭인 PhysX 원뿔도 해부학적으로 비대칭인 가동 범위를 표현할 수 있다.
            // 부모 좌표계만 허용 가동 범위(ROM)의 중앙 쪽으로 회전시킨다.
            // 자식 좌표계까지 같은 편향에 맞추면 효과가 상쇄되므로 그대로 둔다.
            joint.parentFrame = PhysicsJointFrame::FromTransform(
                Invert(parentBody) * Matrix4(parentNeutral * Matrix3(rotation), pivot));
            joint.childFrame = PhysicsJointFrame::FromTransform(Invert(childBody) * Matrix4(childNeutral, pivot));
            joint.swingYLimit = XMConvertToRadians(cone.halfY);
            joint.swingZMin = -XMConvertToRadians(cone.halfZ);
            joint.swingZMax = XMConvertToRadians(cone.halfZ);
            joint.twistMin = XMConvertToRadians(twistMin);
            joint.twistMax = XMConvertToRadians(twistMax);
        }
    }

    bool EvaluatePhysicsPose(const PhysicsSkeleton& skeleton, const std::vector<GraphNode>& pose, const Matrix4& component, std::vector<Matrix4>& world, std::string& error)
    {
        std::vector<Matrix4> scene;

		// 이 부분 SceneTranforms에서 본 부모-자식 관계를 따라서 본의 꼐층을 누적한 변환. 지금 프레임에 필요한 본 구조를 계산한다.(로컬) 
        if (!SceneTransforms(skeleton, pose, component, scene))
        {
            error = "Invalid physics skeleton hierarchy.";
            return false;
        }
        world = scene;

        // scene은 노드단위, 모델의 노드 수만큼
        for (size_t i = 0; i < scene.size(); ++i)
        {
            if (skeleton.meshNodes[i] >= 0)
            {
                // 사용하는 메쉬(여기서는 일반적으로 하나)의 월드 값을 가져와서 로컬본에 다 적용한다.
				// 앞서 SceneTranforms에서 계산한 본의 로컬 변환에 메쉬의 월드 변환을 곱해서, 본이 월드에서 어디에 위치해야 하는지 계산한다.
                world[i] = scene[skeleton.meshNodes[i]] * scene[i];
            }
        }
        error.clear();
        return true;
    }

    Vector3 JointRotationVector(Quaternion rotation)
    {
        XMFLOAT4 q;
        XMStoreFloat4(&q, Normalize(rotation));
        if (q.w < 0)
        {
            q = XMFLOAT4(-q.x, -q.y, -q.z, -q.w);
        }
        const float length = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
        return length > 1e-8f ? Vector3(q.x, q.y, q.z) * (2 * std::atan2(length, q.w) / length) : Vector3(kZero);
    }

    Quaternion ClampArticulationDriveTarget(const PhysicsConstraint& joint, Quaternion rotation,
        std::array<bool, 4>* limitedAxes, float allowedSwingYSign)
    {
        XMFLOAT3 position;
        XMStoreFloat3(&position, JointRotationVector(rotation));
        float values[] = {position.x, position.y, position.z};
        const PhysicsJointMotion motions[] = {joint.twist, joint.swingY, joint.swingZ};
        const float lower[] = {joint.twistMin, -joint.swingYLimit, joint.swingZMin};
        const float upper[] = {joint.twistMax, joint.swingYLimit, joint.swingZMax};
        for (int axis = 0; axis < 3; ++axis)
        {
            if (motions[axis] == PhysicsJointMotion::Locked)
            {
                values[axis] = 0;
            }
            else if (motions[axis] == PhysicsJointMotion::Limited)
            {
                values[axis] = Clamp(values[axis], lower[axis], upper[axis]);
            }
        }
        if (values[1] * allowedSwingYSign < 0.0f)
        {
            values[1] = 0.0f;
        }
        if (limitedAxes)
        {
            *limitedAxes = {AxisChangedByLimit(position.x, values[0]), AxisChangedByLimit(position.y, values[1]),
                AxisChangedByLimit(position.z, values[2]), false};
        }
        const Vector3 vector(values[0], values[1], values[2]);
        const float angle = Length(vector);
        return angle > 1e-8f ? Quaternion(vector / angle, angle) : Quaternion(kIdentity);
    }

    Quaternion EvaluateJointDriveTarget(const PhysicsConstraint& joint, const Matrix4& parentBodyTarget,
        const Matrix4& childBodyTarget, bool clampToLimits)
    {
        // 부모, 자식 관절 프레임의 월드 목표를 가져와서 
		// auto parentJointWorld = parentBodyTarget * joint.parentFrame.GetTransform();
		// auto childJointWorld = childBodyTarget * joint.childFrame.GetTransform();
        // 
		// 자식 관절의 목표를 부모 관절 좌표계로 변환한다.
		// auto relative = invert(parentJointWorld) * childJointWorld;

		// 상대 행렬에서 회전만 꺼내 단위 쿼터니언으로 정규화한다.
		// Quaternion q = Normalize(Quaternion(relative));

        // 처음에는 이해하기 햇갈렸는데 이식을 보면된다.
		// relative = Invert(parentJointWorld) * childJointWorld 원래는 이건데 
		// parentJointWorld * relative = childJointWorld 이게 성립하잖아. 
        // 그래서 맞는말. 따라서 이 작업은 부모 조인트 기준으로 자식 조인트의 회전을 계산하고 그 쿼터니언을 정규화하는것

        Quaternion q = Normalize(Quaternion(Invert(parentBodyTarget * joint.parentFrame.GetTransform()) * (childBodyTarget * joint.childFrame.GetTransform())));

        // Articulation이라면 여기서 종료
        if (!clampToLimits)
        {
            return q;
        }
        return ClampD6DriveTarget(joint, q);
    }

    Quaternion ClampD6DriveTarget(const PhysicsConstraint& joint, Quaternion rotation,
        std::array<bool, 4>* limitedAxes, float allowedSwingYSign)
    {
        Quaternion q = Normalize(rotation);
        XMFLOAT4 v;
        XMStoreFloat4(&v, q);
        if (v.w < 0)
        {
            q = -q;
            XMStoreFloat4(&v, q);
        }
        const float norm = std::sqrt(v.x * v.x + v.w * v.w);
        const Quaternion twist = norm > 1e-7f ? Quaternion(XMVectorSet(v.x / norm, 0, 0, v.w / norm)) : Quaternion(kIdentity);
        XMFLOAT4 s;
        XMStoreFloat4(&s, Normalize(q * ~twist));
        if (s.w < 0)
        {
            s.y = -s.y;
            s.z = -s.z;
            s.w = -s.w;
        }
        float x = norm > 1e-7f ? 2 * std::atan2(v.x, v.w) : 0;
        float y = 4 * std::atan2(s.y, 1 + s.w);
        float z = 4 * std::atan2(s.z, 1 + s.w);
        const std::array<float, 3> requested{x, y, z};
        if (joint.twist == PhysicsJointMotion::Locked)
        {
            x = 0;
        }
        else if (joint.twist == PhysicsJointMotion::Limited)
        {
            x = std::max(joint.twistMin, std::min(joint.twistMax, x));
        }
        if (joint.swingY == PhysicsJointMotion::Locked)
        {
            y = 0;
        }
        else if (joint.swingY == PhysicsJointMotion::Limited)
        {
            y = std::max(-joint.swingYLimit, std::min(joint.swingYLimit, y));
        }
        if (y * allowedSwingYSign < 0.0f)
        {
            y = 0.0f;
        }
        if (joint.swingZ == PhysicsJointMotion::Locked)
        {
            z = 0;
        }
        else if (joint.swingZ == PhysicsJointMotion::Limited)
        {
            z = std::max(joint.swingZMin, std::min(joint.swingZMax, z));
        }
        if (limitedAxes)
        {
            *limitedAxes = {AxisChangedByLimit(requested[0], x), AxisChangedByLimit(requested[1], y),
                AxisChangedByLimit(requested[2], z), false};
        }
        if (joint.swingY == PhysicsJointMotion::Limited && joint.swingZ == PhysicsJointMotion::Limited &&
            !joint.HasAsymmetricSwingZLimit())
        {
            // 스윙 각도 좌표에서 PhysX ConeLimitHelperTanLess의 타원과 일치하도록 처리한다.
            // 각 축을 따로 제한하는 것만으로는 대각선 방향의 범위 초과를 잡을 수 없다.
            const float r = std::sqrt(y * y / (joint.swingYLimit * joint.swingYLimit) + z * z / (joint.swingZMax * joint.swingZMax));
            if (r > 1)
            {
                const float coneY = y / r;
                const float coneZ = z / r;
                if (limitedAxes)
                {
                    (*limitedAxes)[3] = AxisChangedByLimit(y, coneY) || AxisChangedByLimit(z, coneZ);
                }
                y = coneY;
                z = coneZ;
            }
        }
        const float ty = std::tan(y * .25f);
        const float tz = std::tan(z * .25f);
        const float r2 = ty * ty + tz * tz;
        const Quaternion swing(XMVectorSet(0, 2 * ty / (1 + r2), 2 * tz / (1 + r2), (1 - r2) / (1 + r2)));
        return Normalize(swing * Quaternion(Vector3(kXUnitVector), x));
    }

    bool OverridePhysicsPose(const PhysicsSkeleton& skeleton, const std::vector<GraphNode>& source,
        const Matrix4& component, const std::vector<int>& nodes, const std::vector<Matrix4>& targets,
        std::vector<GraphNode>& result)
    {
        std::vector<Matrix4> scene;
        if (nodes.size() != targets.size() || !SceneTransforms(skeleton, source, component, scene))
        {
            return false;
        }
        const std::vector<Math::Matrix4> sourceScene = scene;
        std::vector<int> bodyAtNode(source.size(), -1);
        for (size_t i = 0; i < nodes.size(); ++i)
        {
            if (nodes[i] < 0 || nodes[i] >= static_cast<int>(source.size()) || skeleton.meshNodes[nodes[i]] < 0)
            {
                return false;
            }
            bodyAtNode[nodes[i]] = static_cast<int>(i);
        }
        result = source;
        for (size_t i = 0; i < result.size(); ++i)
        {
            const int parent = skeleton.parents[i], mesh = skeleton.meshNodes[i];
            const Matrix4 parentWorld = parent < 0 ? component : scene[parent];
            if (bodyAtNode[i] >= 0)
            {
                // Model.cpp에서 스켈레톤 루트는 의도적으로 씬 부모를 건너뛴다.
                const Matrix4 desired = Invert(sourceScene[mesh]) * targets[bodyAtNode[i]];
                result[i].xform = result[i].skeletonRoot ? desired : Invert(parentWorld) * desired;
                result[i].staleMatrix = false; // 센티미터 단위로 가져온 경우까지 포함해 원래 스케일과 전단을 정확히 보존한다.
            }
            scene[i] = result[i].skeletonRoot ? Local(result[i]) : parentWorld * Local(result[i]);
        }
        return true;
    }

    bool BuildMixamoPhysicsAsset(const PhysicsSkeleton& skeleton, const std::vector<GraphNode>& reference,
        PhysicsAsset& result, std::string& error)
    {
        std::vector<Matrix4> world;
        if (!EvaluatePhysicsPose(skeleton, reference, Matrix4(kIdentity), world, error))
        {
            return false;
        }
        const std::function<int(const std::string&)> find = [&](const std::string& suffix) -> int
        {
            for (size_t i = 0; i < skeleton.names.size(); ++i)
            {
                const std::string& name = skeleton.names[i];
                const std::string::size_type colon = name.find_last_of(':');
                if (name.substr(colon == std::string::npos ? 0 : colon + 1) == suffix && skeleton.meshNodes[i] >= 0)
                {
                    return static_cast<int>(i);
                }
            }
            return -1;
        };
        // de Leva(1996) 표 4의 남성 표본을 사용하며 기준 체중은 73kg이다. 팔다리 질량 비율은
        // 각각 한쪽 기준이다. DOI: https://doi.org/10.1016/0021-9290(95)00178-6
        // 머리/목과 몸통/어깨의 그룹 구분은 Karatsidis 외(2017)의 표 1을 따른다.
        // 표 1 출처: https://doi.org/10.3390/s17010075
        // 젊은 성인 남성의 참고값이며, 한국인이나 세계 인구 전체의 평균은 아니다.
        constexpr float totalMassKg = 73.0f;
        // Roos 외(2020) 표 3: 남성 모델의 머리 4.20kg, 목 1.66kg.
        // https://doi.org/10.1371/journal.pone.0219954
        // 이 연구에서는 그룹 내부 비율만 가져오고, de Leva의 전체 비율 6.94%는 유지한다.
        // 서로 다른 연구를 연결한 근사값이다. 작은 충돌 캡슐의 부피만으로
        // 목 전체 조직의 부피를 신뢰성 있게 추정할 수는 없다.
        constexpr float neckShare = 1.66f / (4.20f + 1.66f);
        enum MassGroup
        {
            Pelvis,
            MiddleTrunk,
            UpperTrunk,
            Neck,
            Head,
            LeftUpperArm,
            LeftForearm,
            LeftHand,
            RightUpperArm,
            RightForearm,
            RightHand,
            LeftThigh,
            LeftShank,
            LeftFoot,
            RightThigh,
            RightShank,
            RightFoot,
            MassGroupCount
        };
        constexpr float massFractions[MassGroupCount] = {
            .1117f, .1633f, .1596f, .0694f * neckShare, .0694f * (1.0f - neckShare),
            .0271f, .0162f, .0061f, .0271f, .0162f, .0061f,
            .1416f, .0433f, .0137f, .1416f, .0433f, .0137f};
        struct Part
        {
        public:
            const char* bone;
            const char* end;
            float radius;
            MassGroup massGroup;
            PhysicsShapeType shape;
        };
        // 손가락, 발가락, 말단 표시 노드를 제외한 Mixamo의 모든 관절 본을 포함한다.
        // 척추/목/쇄골 바디를 유지해 머리와 위팔을 Spine2에 바로 붙이는 대신
        // 조인트가 실제 본 계층을 따르도록 한다.
        // 손가락/발가락은 별도 바디를 만들지 않으며, 해당 질량은 손/발에 포함한다.
        const Part parts[] = {
            {"Hips", "Spine", .13f, Pelvis, PhysicsShapeType::Box},
            {"Spine", "Spine1", .115f, MiddleTrunk, PhysicsShapeType::Box},
            {"Spine1", "Spine2", .125f, MiddleTrunk, PhysicsShapeType::Box},
            {"Spine2", "Neck", .13f, UpperTrunk, PhysicsShapeType::Box},
            {"Neck", "Head", .04f, Neck, PhysicsShapeType::Capsule},
            {"Head", "HeadTop_End", .09f, Head, PhysicsShapeType::Capsule},
            {"LeftShoulder", "LeftArm", .035f, UpperTrunk, PhysicsShapeType::Capsule},
            {"LeftArm", "LeftForeArm", .05f, LeftUpperArm, PhysicsShapeType::Capsule},
            {"LeftForeArm", "LeftHand", .04f, LeftForearm, PhysicsShapeType::Capsule},
            {"LeftHand", "LeftHandMiddle1", .035f, LeftHand, PhysicsShapeType::Capsule},
            {"RightShoulder", "RightArm", .035f, UpperTrunk, PhysicsShapeType::Capsule},
            {"RightArm", "RightForeArm", .05f, RightUpperArm, PhysicsShapeType::Capsule},
            {"RightForeArm", "RightHand", .04f, RightForearm, PhysicsShapeType::Capsule},
            {"RightHand", "RightHandMiddle1", .035f, RightHand, PhysicsShapeType::Capsule},
            {"LeftUpLeg", "LeftLeg", .075f, LeftThigh, PhysicsShapeType::Capsule},
            {"LeftLeg", "LeftFoot", .055f, LeftShank, PhysicsShapeType::Capsule},
            {"LeftFoot", "LeftToeBase", .045f, LeftFoot, PhysicsShapeType::Capsule},
            {"RightUpLeg", "RightLeg", .075f, RightThigh, PhysicsShapeType::Capsule},
            {"RightLeg", "RightFoot", .055f, RightShank, PhysicsShapeType::Capsule},
            {"RightFoot", "RightToeBase", .045f, RightFoot, PhysicsShapeType::Capsule}};
        PhysicsAsset candidate;
        std::vector<int> nodes;
        std::vector<double> bodyVolumes;
        double groupVolumes[MassGroupCount]{};
        for (const Part& part : parts)
        {
            const int node = find(part.bone), end = find(part.end);
            if (node < 0 || end < 0)
            {
                error = "Mixamo PA preset cannot find bone: " + std::string(node < 0 ? part.bone : part.end);
                return false;
            }
            const Vector3 endpoint(Invert(PhysicsBoneFrame(world[node])) * Vector3(world[end].GetW()));
            const float length = Length(endpoint);
            if (!std::isfinite(length) || length < .005f)
            {
                error = "Invalid Mixamo bone length.";
                return false;
            }
            const Vector3 axis = endpoint / length;
            const float dot = Clamp(float(axis.GetX()), -1.0f, 1.0f);
            Quaternion rotation(kIdentity);
            if (dot < -.9999f)
            {
                rotation = Quaternion(Vector3(kYUnitVector), XM_PI);
            }
            else if (dot < .9999f)
            {
                rotation = Quaternion(Normalize(Cross(Vector3(kXUnitVector), axis)), std::acos(dot));
            }
            PhysicsBody body;
            body.bone = skeleton.names[node];
            body.woundPriority = body.GetDefaultWoundPriority();
            body.shape = part.shape;
            body.radius = part.radius;
            body.halfLength = Max(.0f, length * .5f - body.radius);
            // 몸통 박스는 각자 담당하는 본 구간만 덮는다. 반길이에 고정 최솟값 7cm를 적용하면
            // 추가된 짧은 척추 바디끼리 겹치게 된다.
            body.halfExtents = XMFLOAT3(length * .45f, part.radius, part.radius * .7f);
            XMStoreFloat3(&body.offset, endpoint * .5f);
            XMStoreFloat4(&body.rotation, rotation);
            const double radius = body.radius;
            const double volume = body.shape == PhysicsShapeType::Box
                ? 8.0 * body.halfExtents.x * body.halfExtents.y * body.halfExtents.z
                : XM_PI * radius * radius * (2.0 * body.halfLength + 4.0 * radius / 3.0);
            bodyVolumes.push_back(volume);
            groupVolumes[part.massGroup] += volume;
            candidate.bodies.push_back(body);
            nodes.push_back(node);
        }
        // de Leva 모델은 16개 부위이고 이 리그는 20개 바디다. 머리/목은 위에서 나눈다.
        // 몸통의 각 그룹 질량은 보존하고, 그룹 내부에서만 콜라이더 부피에 비례해 나눈다.
        // 이때 밀도는 균일하다고 가정한다. 추가적인 몸통 분할과 Mixamo의 해부학적 경계는
        // 근사값이며, 측정된 뼈별 질량 비율은 아니다.
        // 어깨는 상부 몸통에 속하므로 전체 체중에 별도 질량을 더하지 않는다.
        // PhysX의 질량 중심/관성은 연구의 텐서가 아니라 기본 형상에서 계산한다.
        for (size_t i = 0; i < candidate.bodies.size(); ++i)
        {
            const MassGroup group = parts[i].massGroup;
            candidate.bodies[i].mass = static_cast<float>(
                totalMassKg * massFractions[group] * bodyVolumes[i] / groupVolumes[group]);
        }

        const std::function<Math::Vector3(int)> position = [&](int node) -> Math::Vector3
        {
            return Vector3(world[node].GetW());
        };
        const Vector3 left = Normalize(position(find("LeftUpLeg")) - position(find("RightUpLeg")));
        const Vector3 upHint = position(find("Neck")) - position(find("Hips"));
        if (float(LengthSquare(Cross(left, upHint))) < 1e-8f)
        {
            error = "Mixamo PA preset needs an upright reference skeleton.";
            return false;
        }
        const Vector3 up = Normalize(upHint - left * Dot(left, upHint));
        const Vector3 forward = Normalize(Cross(left, up));
        std::vector<Vector3> longitudinal;
        for (size_t i = 0; i < nodes.size(); ++i)
        {
            longitudinal.push_back(Normalize(position(find(parts[i].end)) - position(nodes[i])));
        }
        Vector3 radial[2];
        for (int side = 0; side < 2; ++side)
        {
            const std::string prefix = side == 0 ? "Left" : "Right";
            const int index = find(prefix + "HandIndex1"), pinky = find(prefix + "HandPinky1");
            if (index < 0 || pinky < 0 || float(LengthSquare(position(index) - position(pinky))) < 1e-8f)
            {
                error = "Mixamo PA preset needs hand landmarks to calibrate wrist orientation.";
                return false;
            }
            radial[side] = Normalize(position(index) - position(pinky));
            // 프리셋은 가져온 T 포즈를 기준으로 보정하며, 샘플링한 애니메이션 프레임은 사용하지 않는다.
            // 굽힘 축을 정할 수 없는 퇴화된 경우에는 NaN을 만드는 대신 거부한다.
            for (const char* suffix : {"Arm", "ForeArm", "Hand"})
            {
                const int body = candidate.FindBody(skeleton.names[find(prefix + suffix)]);
                if (std::abs(float(Dot(longitudinal[body], forward))) > .95f ||
                    std::abs(float(Dot(longitudinal[body], radial[side]))) > .95f)
                {
                    error = "Mixamo PA preset needs an arms-out reference pose.";
                    return false;
                }
            }
        }

        // 관절 가동 범위(ROM)의 출처이며, 각도 단위는 도다.
        // CDC/Soucie 2011, 20~44세 남성의 수동 가동 범위 평균: 팔꿈치 -0.8~144.6,
        // 무릎 -1~137.7, 고관절 -17.4~130.4,
        // 발목 족저굴곡(발끝 내리기) 54.6 / 배측굴곡(발끝 올리기) 12.7.
        // https://archive.cdc.gov/www_cdc_gov/ncbddd/jointrom/index.html
        // Moromizato 2016 표 1, 남성의 수동 가동 범위 평균(20~29세 남성 42명):
        // 손목 신전/굴곡 79/87, 몸통 신전/굴곡 28.2/37.3,
        // 몸통 측굴 24.8, 회전 52.2, 고관절 외전/내전 32.1/13.7,
        // 고관절 외회전/내회전 46.7/37.1, 어깨 수평 신전/굴곡 54.3/130.7,
        // 어깨 외전 179.8, 외회전/내회전 91.5/58.4.
        // https://doi.org/10.1186/s40101-016-0112-8
        // Reynolds 2009 표 5, 남녀 혼합 표본에서 측정한 목 전체의 능동 가동 범위 합계:
        // 굴곡+신전 125, 좌우 측굴 79.8, 회전 131.
        // https://doi.org/10.1007/s00586-009-0894-z
        // 편집 가능한 참고 범위이며, 모든 사람에게 적용되는 절대적인 한계는 아니다.
        // 고정 원뿔만으로는 자세에 따라 달라지는 인체의 결합 운동 제한을 재현할 수 없다.
        // 팔꿈치/무릎은 순수 힌지를 사용한다. 아래팔 회내/회외에는 별도의 축 회전 조인트가
        // 필요하며, 이는 팔꿈치 굽힘 제한에 포함되지 않는다.
        //
        // 부모 프레임을 기울여 제한 범위의 중심을 옮기지 않고 기준 T포즈를 0도로 쓴다.
        // 기존 제한각 수치는 유지하며, 상체의 부모·자식 축은 같은 기준 축에 맞춘다.
        // 따라서 위의 비대칭 측정 범위를 그대로 재현하는 값은 아니며, 필요하면
        // 정렬된 관절 좌표계에서 각도 한계를 별도로 조정한다.
        for (size_t i = 1; i < nodes.size(); ++i)
        {
            int parent = skeleton.parents[nodes[i]];
            int parentBody = -1;
            while (parent >= 0)
            {
                parentBody = candidate.FindBody(skeleton.names[parent]);
                if (parentBody >= 0)
                {
                    break;
                }
                parent = skeleton.parents[parent];
            }
            if (parentBody < 0)
            {
                error = "Mixamo PA preset has disconnected limbs.";
                return false;
            }
            PhysicsConstraint joint;
            joint.parentBone = candidate.bodies[parentBody].bone;
            joint.childBone = candidate.bodies[i].bone;
            const Matrix4 parentWorld = PhysicsBoneFrame(world[parent]) * candidate.bodies[parentBody].GetLocalTransform();
            const Matrix4 childWorld = PhysicsBoneFrame(world[nodes[i]]) * candidate.bodies[i].GetLocalTransform();
            const std::string name(parts[i].bone);
            const bool isLeft = name.find("Left") == 0;
            const float side = isLeft ? 1.0f : -1.0f;
            const Vector3 x = longitudinal[i];
            const Vector3 parentX = longitudinal[parentBody];
            Matrix3 parentAxes = AnatomicalAxes(up, left);
            Matrix3 childAxes = parentAxes;
            AnatomicalCone cone{};
            float twistMin = -1;
            float twistMax = 1; // 잠긴 축에서는 무시된다.
            if (name.find("Spine") == 0)
            {
                // 리그의 조인트 3개가 몸통 전체의 가동 범위를 동일하게 나눠 가진다.
                // 리그에 맞춘 근사 배분이며, 척추뼈별 가동 범위 측정값은 아니다.
                cone = {0, 0, 10.916667f, 8.347644f};
                twistMax = 52.2f / 3;
                twistMin = -twistMax;
            }
            else if (name == "Neck" || name == "Head")
            {
                // 목 전체 굽힘 회전폭 125도를 리그의 Neck/Head 조인트에 60:40으로 나눈다.
                // 중심 편향을 없애 T포즈 0도를 기준으로 양방향에 같은 반각을 적용한다.
                // 리그 내 배분은 모델링상의 선택이다.
                // 이 두 조인트는 해부학적으로 실제 척추뼈 두 개를 나타내는 것이 아니다.
                const bool neck = name == "Neck";
                cone = neck ? AnatomicalCone{0, 0, 37.5f, 24.121613f}
                            : AnatomicalCone{0, 0, 25, 16.078565f};
                twistMax = 65.5f * (neck ? .6f : .4f);
                twistMin = -twistMax;
            }
            else if (name.find("Shoulder") != std::string::npos)
            {
                // Shoulder 본이 어깨이음을 대신한다. 이 리그에는 별도의 견갑골 바디가 없다.
                // 기준 T포즈에서 부모와 자식이 같은 축을 사용한다.
                parentAxes = AnatomicalAxes(left * side, up * -side);
                childAxes = parentAxes;
                // 대기/걷기/달리기 보고서의 결합 스윙을 수용하는 튜닝 범위다.
                // 각 축 최대값뿐 아니라 타원 경계에도 여유를 두며, 해부학적 ROM 측정값은 아니다.
                cone = {0, 0, 30, 35};
                // 실제 추종 궤적에도 여유를 두어 PD 비교 중 경계 반력이 개입하지 않게 한다.
                twistMin = -8;
                twistMax = 8;
            }
            else if (name == "LeftArm" || name == "RightArm")
            {
                // 위팔을 따르는 자식 기준 축을 부모에도 적용해 T포즈의 상대 회전을 없앤다.
                parentAxes = AnatomicalAxes(x, Cross(x, forward));
                childAxes = parentAxes;
                // 애니메이션 추종용으로 넓혀 둔 반각은 유지하고 중심 편향만 제거한다.
                cone = {0, 0, 90, 90};
                twistMin = isLeft ? -91.5f : -58.4f;
                twistMax = isLeft ? 58.4f : 91.5f;
            }
            else if (name.find("ForeArm") != std::string::npos)
            {
                // 굽힘에는 트위스트 X축을 사용한다. 좌우 X축을 대칭으로 잡아
                // 양쪽 모두 양의 트위스트에서 아래팔이 앞으로 굽혀지게 한다. Y축은 각 아래팔을 따라
                // 초록색 각도 표시가 실제 팔꿈치 굽힘을 나타내도록 한다.
                parentAxes = HingeAxes(x, Cross(x, forward));
                childAxes = parentAxes;
                // 걷기 보고서의 아래팔 목표는 Y 최대 23.4도, Z 최대 16.2도의
                // 보조 회전을 포함한다. 두 축을 잠그면 굽힘이 정상이어도 목표가 약 20도 잘린다.
                // 길이 방향 회전은 굽힘과 결합되어 두 스윙 성분에 나뉘므로 둘 다 Limited로 둔다.
                // 대각선 타원 한도에도 여유를 둔 리그 튜닝값이며, 해부학적 ROM 측정값은 아니다.
                cone = {0, 0, 30, 22};
                twistMin = -.8f;
                twistMax = 144.6f;
                joint.swingY = joint.swingZ = PhysicsJointMotion::Limited;
            }
            else if (name.find("Hand") != std::string::npos)
            {
                const Vector3 hinge = radial[isLeft ? 0 : 1] * -side;
                parentAxes = AnatomicalAxes(x, hinge);
                childAxes = parentAxes;
                // 애니메이션 추종을 위해 넓혀 둔 스윙 반각과 트위스트 한계는 유지한다.
                // 부모 중심 편향을 제거했으므로 각도 한계는 T포즈의 0도를 기준으로 해석한다.
                // 리그의 손 본에 들어 있는 축 회전을 수용하는 근사이며,
                // 생리학적인 손목 회내 동작이나 별도의 아래팔 축 회전 조인트를 의미하지 않는다.
                cone = {0, 0, 83.083931f, 30};
                twistMin = -45;
                twistMax = 45;
            }
            else if (name.find("UpLeg") != std::string::npos)
            {
                // T포즈에서 양쪽 고관절의 +X는 무릎, +Y는 캐릭터 오른쪽, +Z는 뒤쪽을 향한다.
                // 실제 허벅지 방향에 직교하도록 보정한 같은 축을 부모와 자식에 적용한다.
                parentAxes = AnatomicalAxes(x, -left);
                childAxes = parentAxes;
                // 부모 좌표계의 기울기 보정을 제거하고, 제한각 수치는 직접 조정할 수 있게 유지한다.
                cone = {0, 0, 83, 37.496596f};
                twistMin = isLeft ? -46.7f : -37.1f;
                twistMax = isLeft ? 37.1f : 46.7f;
            }
            else if (name.find("Leg") != std::string::npos)
            {
                // D6의 트위스트 X축으로 굽힌다. X축은 무릎을 가로지르고 Y축은 다리를 따른다.
                // 양쪽 모두 양의 X 회전에서 정강이가 뒤로 굽혀진다.
                // 이 조인트 축들은 캡슐의 X축과 별개다.
                parentAxes = HingeAxes(parentX, left);
                childAxes = HingeAxes(x, left);
                // 걷기 목표의 보조 회전은 Y 최대 20.5도, Z 최대 9.8도다.
                // 단일 축 최대값만 맞추면 결합된 타원 한도에서 다시 잘리므로 여유를 둔다.
                // 이는 이 리그의 애니메이션을 위한 근사이며, 실제 무릎의 독립적인 측굴 ROM이 아니다.
                cone = {0, 0, 26, 16};
                twistMin = -1;
                twistMax = 137.7f;
                joint.swingY = joint.swingZ = PhysicsJointMotion::Limited;
            }
            else // 발은 발목에서 발가락으로 향하는 캡슐 X축 대신 가상의 아래쪽 축을 사용한다.
            {
                // T포즈에서 +X는 정강이 아래쪽, +Y는 캐릭터 오른쪽, +Z는 뒤쪽을 향한다.
                // 같은 축을 부모와 자식에 적용해 기준 자세의 상대 회전을 0으로 맞춘다.
                parentAxes = AnatomicalAxes(parentX, -left);
                childAxes = parentAxes;
                // 부모 좌표계의 기울기 보정을 제거하고, 제한각 수치는 직접 조정할 수 있게 유지한다.
                cone = {0, 0, 82, 38};
                twistMin = -25;
                twistMax = 25;
            }
            SetAnatomicalFrames(joint, parentWorld, childWorld, position(nodes[i]),
                parentAxes, childAxes, cone, twistMin, twistMax);
            candidate.constraints.push_back(joint);
        }
        if (!candidate.Validate(error))
        {
            return false;
        }
        ConfigureDefaultDrives(candidate);
        for (PARS::PhysicsConstraint& joint : candidate.constraints)
        {
            const MassGroup group = parts[candidate.FindBody(joint.childBone)].massGroup;
            if (group == LeftHand || group == RightHand || group == LeftFoot || group == RightFoot)
            {
                // 레퍼런스 erLimb.cpp의 손목/발목 dampingMult=3을 프리셋 값으로 드러낸다.
                // 주파수는 16을 유지하며, 에디터에서 보이는 감쇠비만 1 -> 3으로 설정한다.
                for (PARS::PhysicsAngularDrive& drive : joint.drives)
                {
                    drive.dampingRatio = 3.0f;
                }
            }
            if (group == LeftShank || group == RightShank)
            {
                // 무릎의 기존 토크 여유는 유지하되, 반응 속도와 감쇠비는 다른 관절과 같은 기본값을 쓴다.
                for (PARS::PhysicsAngularDrive& drive : joint.drives)
                {
                    drive.maxTorque *= 2;
                }
            }
        }
        result = std::move(candidate);
        return true;
    }
}
