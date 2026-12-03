#pragma once

#include <string>

namespace PARS
{
    class SkeletalMeshComponent;
}

namespace FootProjectionSettings
{
    bool Load(const std::wstring& path, PARS::SkeletalMeshComponent& mesh, std::string& message, bool bufferOnly = false);
    bool Save(const std::wstring& path, const PARS::SkeletalMeshComponent& mesh, std::string& message, bool bufferOnly = false);
}
