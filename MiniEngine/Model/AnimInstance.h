#pragma once

#include "Animation.h"
#include "MotionMatching.h"
#include <memory>
#include <string>
#include <vector>

class Model;

namespace PARS
{
    class SkeletalMeshComponent;

    // Actor의 컴포넌트 목록이 아니라 SkeletalMeshComponent가 소유한다.
    // CPU 포즈를 계산하며, GPU 스키닝과 업로드는 메시 컴포넌트가 담당한다.
    class AnimInstance
    {
    private:
        struct Clip
        {
        public:
            std::string name;
            std::shared_ptr<const Model> source;
            uint32_t animationIndex;
        };

        struct MotionFrameGroup
        {
        public:
            MotionFrameRange range;
            std::vector<MotionClipSelection> clips;
        };

        struct MotionDatabase
        {
        public:
            Math::Vector3 bindForwardInPelvis{Math::kZUnitVector};
            std::vector<MotionFrame> frames;
            std::array<MotionFrameGroup, static_cast<std::size_t>(MotionFrameUsage::Count)> groups;
            std::array<size_t, 3> upperBodyJoints{};
            std::vector<bool> upperBodyMask;
            int pelvisNode = -1;
        };

    public:
        explicit AnimInstance(SkeletalMeshComponent& owner)
            : m_Owner(owner)
        {
        }
        virtual ~AnimInstance() = default;
        AnimInstance(const AnimInstance&) = delete;

    public:
        void Initialize(std::shared_ptr<const Model> skeleton);
        bool AddAnimation(const std::string& name, std::shared_ptr<const Model> source, uint32_t animationIndex = 0);
        // 등록한 클립의 포즈를 샘플링해 검색 후보를 한 번에 교체한다.
        bool BuildMotionFrames(const std::vector<MotionClipSelection>& clips, std::string& error);
        // 같은 기준 메시를 쓰는 캐릭터가 동일한 클립 번호로 후보 배열을 공유한다.
        bool ShareMotionFramesFrom(const AnimInstance& source, std::string& error);
        MotionMatchResult FindMotionMatch(MotionFrameUsage usage, const MotionFeatures& currentFeatures,
            const WalkingSwing& swing = {}, float desiredSwingTime = 0.0f, uint32_t requiredClip = UINT32_MAX) const;
        MotionMatchResult FindImpactPoseMatch(MotionFrameUsage usage, uint32_t requiredClip = UINT32_MAX) const;
        bool SampleUpperBodyPose(uint32_t clip, float time, float weight, std::vector<GraphNode>& pose,
            const std::vector<GraphNode>* basePose = nullptr, const std::vector<GraphNode>* upperBlendSource = nullptr) const;
        MotionMatchResult FindCrossStepMatch(const WalkingSwing& swing, float duration) const;
        bool PlayAnimation(uint32_t index, bool loop = true, float startTime = 0.0f);
        // 시작 시점을 지정해 발 디딤 위상을 맞출 수 있다. 일반 전환에서는 두 클립의 시간을 함께 진행한다.
        bool TransitionToAnimation(uint32_t index, float duration = 0.2f, bool loop = true, float startTime = 0.0f,
            const std::vector<GraphNode>* sourcePose = nullptr);
        // 재생 상태를 바꾸지 않고 지정한 클립의 자세를 계산한다.
        bool SampleAnimationPose(uint32_t index, float time, std::vector<GraphNode>& pose) const;
        bool HoldPose(std::vector<GraphNode> pose);
        void Stop();
        void Reset();
        void UpdateAnimation(float deltaTime, bool allowClipSelection = true);

    protected:
        virtual void NativeUpdateAnimation(float deltaTime)
        {
            (void)deltaTime;
        }

    private:
        bool EvaluateClipPose(uint32_t index, float time, std::vector<GraphNode>& pose) const;
        void EvaluatePose();

    public:
        AnimInstance& operator=(const AnimInstance&) = delete;

    public:
        SkeletalMeshComponent& GetOwningComponent() const
        {
            return m_Owner;
        }
        bool IsBlending() const
        {
            return !m_BlendSource.empty();
        }
        float GetBlendAlpha() const
        {
            return IsBlending() ? Math::Clamp(m_BlendElapsed / m_BlendDuration, 0.0f, 1.0f) : 1.0f;
        }
        void SetPlaying(bool playing)
        {
            m_Playing = playing && m_CurrentClip < m_Clips.size();
        }
        bool IsPlaying() const
        {
            return m_Playing;
        }
        size_t GetAnimationCount() const
        {
            return m_Clips.size();
        }
        uint32_t GetCurrentAnimationIndex() const
        {
            return m_CurrentClip;
        }
        float GetAnimationTime() const
        {
            return m_Time;
        }
        float GetAnimationDuration(uint32_t index) const;
        const std::string& GetAnimationName(uint32_t index) const;
        const std::vector<MotionFrame>& GetMotionFrames() const;
        // 해당 용도의 후보가 없으면 frameCount가 0인 구간을 반환한다.
        MotionFrameRange GetMotionFrameRange(MotionFrameUsage usage) const;
        float GetWalkingPlaybackTime(const MotionMatchResult& match, float elapsed) const;
        bool GetMotionHeadingSpace(const Math::Matrix4& pelvis, Math::Matrix3& toHeadingSpace) const;
        const std::vector<GraphNode>& GetPose() const
        {
            return m_Pose;
        }

    private:
        SkeletalMeshComponent& m_Owner;
        std::shared_ptr<const Model> m_Skeleton;
        std::vector<Clip> m_Clips;
        std::shared_ptr<const MotionDatabase> m_MotionDatabase;
        std::vector<GraphNode> m_Pose;
        std::vector<GraphNode> m_BlendSource;
        uint32_t m_BlendSourceClip = 0;
        float m_BlendSourceTime = 0.0f;
        float m_BlendElapsed = 0.0f;
        float m_BlendDuration = 0.2f;
        uint32_t m_CurrentClip = 0;
        float m_Time = 0.0f;
        bool m_BlendSourceLoop = true;
        bool m_AdvanceBlendSource = false;
        bool m_Playing = false;
        bool m_Loop = true;
    };
}
