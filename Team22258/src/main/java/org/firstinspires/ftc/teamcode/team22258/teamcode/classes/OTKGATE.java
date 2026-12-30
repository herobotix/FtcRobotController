package org.firstinspires.ftc.teamcode.team22258.teamcode.classes;

// Device
  import com .qualcomm .robotcore     .hardware    .HardwareMap     ;
  import com .qualcomm .robotcore     .hardware    .Servo           ;
  
// Panels
  import com .bylazar  .configurables .annotations .Configurable    ;
  import com .bylazar  .telemetry                  .TelemetryManager;
  
// Ivy
  import        com .pedropathing .ivy .Command                     ;
  import static com .pedropathing .ivy .commands .Commands .instant ;
  
@Configurable
public class OTKGATE {
  // Intake/Outtake Class
  
  // Definitions
    private Servo GateServo;
    public enum GatePosition                                                    {
      OPENED,
      CLOSED
    }
    GatePosition gatePosition = GatePosition .CLOSED;
    Command OpenGate, CloseGate;
    
  // Functions
    public void         Init            ( HardwareMap hardwareMap             ) {
      // Initialize Gate Servo
        GateServo = hardwareMap.get( Servo .class,"GateServo");
      
      // Init Commands
        OpenGate  = instant(() -> setGatePosition(OTKGATE.GatePosition.OPENED));
        CloseGate = instant(() -> setGatePosition(OTKGATE.GatePosition.CLOSED));
    }
    public void         setGatePosition ( GatePosition inputtedState          ) {
      // Set the State of the Outtake Gate
        gatePosition = inputtedState;
        GateServo.setPosition(
          (inputtedState == GatePosition .OPENED)?1:0
        );
        
    }
    public GatePosition getGatePosition (                                     ) {
      // Get Intake Motor Power
        return gatePosition;
        
    }
    public void         doTelemetry     ( TelemetryManager panelsTelemetry    ) {
      // Preform Telemetry for Otkgate
        panelsTelemetry.debug("Outtake Gate:", (
          (getGatePosition() == GatePosition .OPENED)? ("Open"):
            ("Closed"))
        );
        panelsTelemetry.addLine("");
        
    }
    
}