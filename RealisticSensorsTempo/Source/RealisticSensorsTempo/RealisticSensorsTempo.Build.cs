// RealisticSensorsTempo.Build.cs
// RealisticSensors follows Tempo's geographic time of day and sun (RS ADR-0037). RealisticSensors never references
// this module; it only exposes the neutral IThermalTimeSource hook this module implements.
using UnrealBuildTool;

// NOTE: plain ModuleRules, deliberately, not Tempo's TempoModuleRules. A project WITHOUT Tempo (the thermal host project
// on the binary engine) still compiles every plugin's *.Build.cs into its rules assembly, disabled or not, and a base class
// from Tempo's rules would not resolve there: the plugin must stay harmless to carry disabled.
public class RealisticSensorsTempo : ModuleRules
{
    public RealisticSensorsTempo(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine" });

        // NOTE: GeoReferencing is listed here because TempoGeographic's PUBLIC header TempoGeoReferencingSystem.h includes
        // GeoReferencingSystem.h while TempoGeographic lists GeoReferencing only privately (Tempo e20f56f).
        PrivateDependencyModuleNames.AddRange(new string[] { "RealisticSensors", "TempoGeographic", "GeoReferencing", "SunPosition" });
    }
}
