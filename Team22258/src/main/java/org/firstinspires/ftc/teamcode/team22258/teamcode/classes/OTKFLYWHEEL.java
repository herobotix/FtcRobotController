package org.firstinspires.ftc.teamcode.team22258.teamcode.classes;

// Device
  import com .qualcomm .robotcore     .hardware    .HardwareMap     ;
  
// Panels
  import com .bylazar  .configurables .annotations .Configurable    ;
  import com .bylazar  .telemetry                  .TelemetryManager;
  
// Ivy
  import        com .pedropathing .ivy .Command                     ;
  
@Configurable
public class OTKFLYWHEEL extends FLYWHEEL {
  // Outtake Flywheel Class
  
  // Definitions
    public enum FlywheelState                                                          {
      OFF("Off"),
      MIN("Min"),
      MAX("Max");
      final String string;
      FlywheelState(String string) { this.string=string; }
    }
    private FlywheelState flywheelState = FlywheelState.OFF ;
    public static double // TODO: Make Outtake firing RPM distance-based.
      OFF_RPM =    0,
      MIN_RPM = 2750,
      MAX_RPM = 3200;
    Command FlywheelMax;
    
  // Functions
    public  void          Init                    ( HardwareMap hardwareMap          ) {
      // Initialize Outtake Flywheel
      
      // Init FLYWHEEL
        super.Init( hardwareMap );
      
      // Init Commands
        FlywheelMax = ( Command
          .build()
          .setExecute(() -> setFlywheelState(OTKFLYWHEEL.FlywheelState .MAX ))
          .setDone(()    -> getFlywheelVelocity() > OTKFLYWHEEL .MAX_RPM )
        );
        
    }
    public  void          setFlywheelState        ( FlywheelState inputflywheelState ) {
      // Set the Flywheel's State
        switch(flywheelState = inputflywheelState) {
          case OFF: setFlywheelVelocity(OFF_RPM); break;
          case MIN: setFlywheelVelocity(MIN_RPM); break;
          case MAX: setFlywheelVelocity(MAX_RPM); break;
        }
        
    }
    public  FlywheelState getFlywheelState        (                                  ) {
      // Get Outtake Flywheel State
        return flywheelState;
    }
    public  void          doTelemetry             ( TelemetryManager panelsTelemetry ) {
      // Preform Telemetry for Otkflywheel
        panelsTelemetry.debug("Target  Outtake RPM: ", getFlywheelState().string);
        super.doTelemetry( panelsTelemetry );
        
    }
    
}