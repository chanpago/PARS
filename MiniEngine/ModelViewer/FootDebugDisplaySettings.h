#pragma once

#include <string>

bool WriteFootSettingsFile(const std::wstring& path, const std::string& contents);

struct FootSoleDisplaySettings
{
public:
    bool operator==(const FootSoleDisplaySettings& other) const;

public:
    bool visible = true;
    bool rays = true;
    bool hull = true;
    bool centerOfMass = true;
    bool buffer = true;
    bool footstep = true;
    bool landingComClamp = true;
    bool landingFoot = true;
    bool landingCandidates = false;
    bool recoveryRegions = true;
};

struct FootDebugDisplaySettings
{
public:
    bool Load(const std::wstring& path, std::string& message);
    bool Save(const std::wstring& path, std::string& message) const;

public:
    bool operator==(const FootDebugDisplaySettings& other) const;

public:
    FootSoleDisplaySettings player{false};
    FootSoleDisplaySettings dummy;
    bool movementCapsule = true;
    bool bodyImpactCapsule = true;
    bool dummyFootState = true;
    bool contactOverlay = false;
};
