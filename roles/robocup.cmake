# Shared match stack for the firmware and policy motion providers.
function(robocup_role)
  nuclear_role(
    # FileWatcher, ConsoleLogHandler and Signal Catcher Must Go First
    extension::FileWatcher # Watches configuration files for changes
    support::SignalCatcher # Allows for graceful shutdown
    support::logging::ConsoleLogHandler # `log()` calls show in the console filtered for log level
    # support::logging::MessageLogHandler Configuration
    support::configuration::SoccerConfig # Field description
    support::configuration::GlobalConfig
    # Network
    network::NUClearNet
    network::NetworkForwarder
    network::PlotJuggler
    output::Overview
    output::ImageCompressor
    # Sensors and network (input)
    input::Sensors
    input::Camera
    input::GameController
    input::WhistleDetection
    network::RobotCommunication
    # Vision
    vision::Yolo
    # Localisation
    localisation::FieldLocalisationNLopt
    localisation::BallLocalisation
    localisation::RobotLocalisation
    # Director
    extension::Director
    # Servos
    actuation::Servos
    # Skills
    ${ARGN}
    skill::Look
    # Planners
    planning::PlanWalkPath
    planning::PlanLook
    planning::PlanKick
    planning::GetUpPlanner
    # Strategies
    strategy::FallRecovery
    strategy::StandStill
    strategy::WalkToFieldPosition
    strategy::StrategiseLook
    strategy::WalkToBall
    strategy::FindObject
    # Purposes
    purpose::Soccer
    purpose::FieldPlayer
    purpose::Goalie
    purpose::Attack
    purpose::ReadyAttack
    purpose::Defend
    purpose::Support
    # Platform
    platform::${SUBCONTROLLER}::HardwareIO
    # support::logging::DataLogging
  )
endfunction()
