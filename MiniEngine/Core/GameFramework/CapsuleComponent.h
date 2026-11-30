#pragma once

#include "PrimitiveComponent.h"
#include "../CharacterCollisionRole.h"
#include <cmath>
struct PhysicsQueryCapsule;
class PhysicsWorld;

namespace PARS
{
    // 미터 단위의 +Y 위쪽 캡슐이다. 반높이에는 양 끝의 반구도 포함된다.
    // 이동 쿼리 전용 형상을 소유하며, 디버그 화면에서는 와이어 캡슐로 표시한다.
    class CapsuleComponent : public PrimitiveComponent
    {
    public:
        struct MoveResult
        {
        public:
            bool grounded = false;
            bool ceiling = false;
            bool wall = false;
        };

    public:
        using PrimitiveComponent::PrimitiveComponent;
        ~CapsuleComponent() override;

    public:
        bool SetPhysicsEnabled(bool enabled);
        MoveResult Move(Math::Vector3 displacement, float deltaTime);

    protected:
        void BeginPlay() override;
        void EndPlay() override;
        void PreparePhysics(float) override
        {
            SyncQueryPosition();
        }
        void TickComponent(float) override
        {
            SyncQueryPosition();
        }

    private:
        void SyncQueryPosition();

    public:
        bool SetCapsuleSize(float radius, float halfHeight)
        {
            if (m_QueryCapsule || !std::isfinite(radius) || !std::isfinite(halfHeight) || radius <= 0 || halfHeight <= radius)
            {
                return false;
            }
            m_Radius = radius;
            m_HalfHeight = halfHeight;
            return true;
        }
        float GetRadius() const
        {
            return m_Radius;
        }
        float GetHalfHeight() const
        {
            return m_HalfHeight;
        }
        float GetCylinderHalfHeight() const
        {
            return m_HalfHeight - m_Radius;
        }
        bool HasPhysicsCollision() const
        {
            return m_QueryCapsule != nullptr;
        }
        bool IsPhysicsEnabled() const
        {
            return m_PhysicsEnabled;
        }
        // 수평 차단을 꺼도 중력, 지면 접지와 천장 충돌은 유지한다.
        void SetHorizontalBlockingEnabled(bool enabled)
        {
            m_HorizontalBlockingEnabled = enabled;
        }
        bool IsHorizontalBlockingEnabled() const
        {
            return m_HorizontalBlockingEnabled;
        }
        // 몸통 충돌을 별도 처리할 때도 환경의 벽·바닥 차단은 유지한다.
        void SetCharacterBlockingEnabled(bool enabled)
        {
            m_CharacterBlockingEnabled = enabled;
        }
        bool IsCharacterBlockingEnabled() const
        {
            return m_CharacterBlockingEnabled && m_CharacterCollision != CharacterCollisionRole::ImpactCapsule;
        }
        void SetCharacterCollisionRole(CharacterCollisionRole role);
        Math::BoundingSphere GetLocalBounds() const override
        {
            return Math::BoundingSphere(Math::Vector3(Math::kZero), m_HalfHeight);
        }

    private:
        PhysicsQueryCapsule* m_QueryCapsule = nullptr;
        PhysicsWorld* m_PhysicsWorld = nullptr;
        float m_Radius = 0.3f;
        float m_HalfHeight = 0.9f;
        bool m_PhysicsEnabled = true;
        bool m_HorizontalBlockingEnabled = true;
        bool m_CharacterBlockingEnabled = true;
        CharacterCollisionRole m_CharacterCollision = CharacterCollisionRole::MovementCapsule;
    };
}
