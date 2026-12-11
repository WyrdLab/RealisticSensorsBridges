// RealisticSensorsROS.Build.cs
// The 'ros' output sink for RealisticSensors: RS records -> ROS 2 messages through TempoROS.
// RealisticSensors never references this module.
using UnrealBuildTool;

public class RealisticSensorsROS : ModuleRules
{
    public RealisticSensorsROS(ReadOnlyTargetRules Target) : base(Target)
    {
        PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

        PublicDependencyModuleNames.AddRange(new string[] { "Core", "CoreUObject", "Engine", "DeveloperSettings" });

        // NOTE: rclcpp is listed directly, not only via TempoROS: AddPublisher<T>/Publish<T> instantiate
        // rclcpp templates in THIS module, and UBT does not carry an External module's import libs across
        // TempoROS's DLL boundary (without it: LNK2019 on rcutils_*/rclcpp::QoS).
        PrivateDependencyModuleNames.AddRange(new string[] { "Json", "RealisticSensors", "TempoROS", "rclcpp" });

        // NOTE: every module that depends on TempoROS / rclcpp must enable exceptions (TempoROS README).
        bEnableExceptions = true;
    }
}
