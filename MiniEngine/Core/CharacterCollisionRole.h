#pragma once

#include <cstdint>

namespace PARS
{
    // 캐릭터끼리 만났을 때 이동 캡슐, 피격용 PA, 독립 몸통 캡슐 중 어느 형상을 쓸지 구분한다.
    enum class CharacterCollisionRole : uint8_t
    {
        MovementCapsule,
        RagdollReceiver,
        ImpactCapsule
    };
}
