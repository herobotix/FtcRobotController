package org.firstinspires.ftc.teamcode.team22258.teamcode.classes;

// Pedro Pathing
  import com.pedropathing.follower.Follower;
  import org.firstinspires.ftc.teamcode.team22258.pedroPathing.Constants;
  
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
    private final Pose startPose = p.of(24, 24, 0           );
    private final Pose finalPose = p.of(48, 48, Math.PI / 2 );
    private final Pose ctrlPose  = p.of(36, 60, Math.PI / 4 );
    
  // Path Definitions
    private Path movePath() {
        return line(startPose, finalPose).linear(startPose, finalPose);
      /*return curve(startPose, ctrlPose, finalPose).linear(startPose, finalPose);*/
    }
    
  // Primary Functions
    public       void Init                      (                           ) {
      //Initialization Code
      
      // Init OPMODECORE
        super.Init();
        
      // Init Follower
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        
    }
    protected    void RUN                       (                           ) {
      //Looped Code //TODO: Add Code
        while (opModeIsActive()) {
          doTelemetry();
        }
        
    }
    
}
