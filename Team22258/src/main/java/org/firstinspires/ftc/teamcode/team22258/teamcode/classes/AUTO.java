package org.firstinspires.ftc.teamcode.team22258.teamcode.classes;

// Pedro Pathing
  import com.pedropathing.follower.Follower;
  import org.firstinspires.ftc.teamcode.team22258.pedroPathing.Constants;
  
// Ivy
  import com.pedropathing.ivy.Command;
  import com.pedropathing.ivy.Scheduler;
  
  import static com.pedropathing.ivy.Scheduler.schedule;
  import static com.pedropathing.ivy.Scheduler.execute;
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
  
  // Extra Definitions
    public static double firedThreshold = 3190;
    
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
        Command Fire        = ( Flywheel
          .FlywheelMax
          .then(Intake .IntakeOn )
          .then(Gate   .OpenGate )
          .then(waitUntil(() -> Flywheel
            .getFlywheelVelocity() < firedThreshold
          ))
        );
        Command FireFour = ( repeat
          ( Fire,(4) )
          .then(Intake .IntakeOff )
          .with(Gate   .CloseGate )
        );
        Command HoldPos  = ( hold
          (follower)
        );
        Command GoPark   = ( follow
          (follower, parkPath())
          .then(HoldPos)
        );
        
      // Init Composition
        sequence = ( FireFour
          .then(GoPark)
        );
        
      // Init Follower
        follower = Constants.create( hardwareMap ); assert follower != null;
        follower . setPose         ( startPose   );
        
    }
    protected    void RUN                       (                           ) {
      // Run Code
        schedule(sequence);
      
      //Looped Code
        while (opModeIsActive()) {
          execute();
          doTelemetry();
        }
        
    }
    
}
