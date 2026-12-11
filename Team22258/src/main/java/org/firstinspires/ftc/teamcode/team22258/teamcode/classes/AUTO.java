package org.firstinspires.ftc.teamcode.team22258.teamcode.classes;

// Pedro Pathing
  import com.pedropathing.follower.Follower;
  import org.firstinspires.ftc.teamcode.team22258.pedroPathing.Constants;
  
// Pedro Pathing - Ivy
  import com.pedropathing.ivy.Command;
  import com.pedropathing.ivy.Scheduler;
  
  import static com.pedropathing.ivy.commands.Commands.*;
  import static com.pedropathing.ivy.groups.Groups.*;
  import static com.pedropathing.ivy.pedro.PedroCommands.*;

// Panels
  import com.bylazar.configurables.annotations.Configurable;
  
// Pose
  import com.pedropathing.api.PoseFactory;
  import com.pedropathing.math.Pose;
  
// Paths
  import static com.pedropathing.api.Paths.*;
  import com.pedropathing.paths.Path;
  
@Configurable
abstract public class AUTO extends OPMODECORE {
  //Autonomous Code
  
  // Alliance Definition
    protected boolean isRedAlliance;
    
  // Path Definitions
    private Follower follower;
    private final PoseFactory p = PoseFactory.radians();
  
  // Pose Definitions
    private final Pose startPose = p.of(56, 9  , Math.PI/2 );
    private final Pose parkPose  = p.of(9 , 100, Math.PI/2 );
    private final Pose ctrlPose  = p.of(32, 9  ,         0 );
    
  // Path Definitions
    private Path parkPath() {
      return curve(startPose, ctrlPose, parkPose).linear(startPose, parkPose);
    }
    
  // Ivy Definitions
    Command sequence;
    
  // Primary Functions
    public       void Init                      (                           ) {
      //Initialization Code
      
      // Reset Scheduler
        Scheduler.reset();
        
      // Init OPMODECORE
        super.Init();
        
      // Init Commands
        Command FlywheelMax = ( Command.build()
          .setExecute(() -> Flywheel.setFlywheelState(OTKFLYWHEEL.FlywheelState .MAX ))
          .setDone(() -> Flywheel.getFlywheelVelocity() > OTKFLYWHEEL .MAX_RPM )
          .requiring(Flywheel)
        );
        Command openGate  = instant(() -> Gate.setGatePosition(OTKGATE.GatePosition.OPENED));
        Command closeGate = instant(() -> Gate.setGatePosition(OTKGATE.GatePosition.CLOSED));
        Command goPark    = follow  (follower, parkPath() );
        Command holdPos   = hold    (follower             );
        
      // Init Composition
        Command sequence = sequential( // Set Flywheel to Max, wait 200ms, then open the Gate.
          FlywheelMax,
          openGate,
          closeGate,
          goPark,
          holdPos
        );
        
      // Init Follower
        follower = Constants.create( hardwareMap );
        follower . setPose         ( startPose   );
        
    }
    protected    void RUN                       (                           ) {
      // Run Code
        Scheduler.schedule(sequence);
      
      //Looped Code
        while (opModeIsActive()) {
          Scheduler.execute();
          doTelemetry();
        }
        
    }
    
}
