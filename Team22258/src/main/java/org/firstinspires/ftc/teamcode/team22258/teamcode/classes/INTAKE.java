package org .firstinspires .ftc .teamcode .team22258 .teamcode .classes;

// Device
  import com .qualcomm .robotcore     .hardware    .HardwareMap     ;
  import com .qualcomm .robotcore     .hardware    .DcMotor         ;
  
// Panels
  import com .bylazar  .configurables .annotations .Configurable    ;
  import com .bylazar  .telemetry                  .TelemetryManager;
  
// Ivy
  import        com .pedropathing .ivy .Command                     ;
  import static com .pedropathing .ivy .commands .Commands .instant ;
  
@Configurable
public class INTAKE {
  // Intake Code
  
  // Definitions
    private DcMotor IntakeMotor;
    Command IntakeOn, IntakeOff;
    
  // Functions
    public void   Init                ( HardwareMap hardwareMap          )  {
      // Initialize Intake
        IntakeMotor = hardwareMap.get( DcMotor .class, "IntakeMotor" );
        IntakeMotor . setPower       ( 0                                        );
        IntakeMotor . setDirection   ( DcMotor.Direction .FORWARD               );
        
      // Init Commands
        IntakeOn  = instant(() -> setIntakeMotorPower(1));
        IntakeOff = instant(() -> setIntakeMotorPower(0));
        
    }
    public void   setIntakeMotorPower ( double power                     )  {
      // Set Intake Motor Power
        IntakeMotor.setPower( power );
        
    }
    public double getIntakeMotorPower (                                  )  {
      // Get Intake Motor Power
        return IntakeMotor.getPower();
        
    }
    public void   doTelemetry         ( TelemetryManager panelsTelemetry )  {
      // Preform Telemetry for Intake
        panelsTelemetry.debug(
          ( "Intake Power |"      ),
          ( getIntakeMotorPower() )
        );
        panelsTelemetry.addLine("");
        
    }
    
}