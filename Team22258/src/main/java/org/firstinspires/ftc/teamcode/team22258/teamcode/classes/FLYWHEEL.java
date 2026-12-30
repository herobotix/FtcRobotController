package org.firstinspires.ftc.teamcode.team22258.teamcode.classes;

// Device
  import com .qualcomm .robotcore     .hardware    .HardwareMap     ;
  import com .qualcomm .robotcore     .hardware    .DcMotorEx       ;
  import com .qualcomm .robotcore     .hardware    .PIDFCoefficients;
  
// Panels
  import com .bylazar  .configurables .annotations .Configurable    ;
  import com .bylazar  .telemetry                  .TelemetryManager;
  
@Configurable
public class FLYWHEEL {
  // Flywheel Class
  
  // Definitions
    protected     DcMotorEx         FlywheelMotor;
    public enum   FlywheelDirection                                                       {
      FORWARDS(+1),
      REVERSED(-1);
      final double value;
      FlywheelDirection(double value) { this.value=value; }
    }
    public        FlywheelDirection flywheelDirection = FlywheelDirection.FORWARDS ;
    private final double            TPSPerRPM = 28. / 60.;
    // 28 TicksPerRevolutionOfFlywheel // 60 secondsPerMinute
    public enum FlywheelPIDF                                                              {
      P(  20),
      I(   0),
      D(   0),
      F(12.5); // Feedforward = 32767 / 2620 = 12.5 // VMAX tps 2620
      final double value;
      FlywheelPIDF(double value) { this.value=value; }
    }
    
  // Functions
    public     void          Init                    ( HardwareMap hardwareMap          ) {
      // Initialize Flywheel
      
      // Map Hardware
        FlywheelMotor = hardwareMap.get( DcMotorEx .class,"FlywheelMotor");
        
      // Set Motor Behaviors
        FlywheelMotor.setDirection         ( DcMotorEx.Direction         .FORWARD                );
        FlywheelMotor.setZeroPowerBehavior ( DcMotorEx.ZeroPowerBehavior .FLOAT                  );
        FlywheelMotor.setMode              ( DcMotorEx.RunMode           .STOP_AND_RESET_ENCODER );
        
      // flywheel PIDF Coefficients
        PIDFCoefficients flywheelPIDF = new PIDFCoefficients(
          FlywheelPIDF.P.value, FlywheelPIDF.I.value, FlywheelPIDF.D.value, FlywheelPIDF.F.value
        );
        FlywheelMotor.setPIDFCoefficients  ( DcMotorEx.RunMode   .RUN_USING_ENCODER, flywheelPIDF );
        FlywheelMotor.setMode              ( DcMotorEx.RunMode   .RUN_USING_ENCODER               );
        FlywheelMotor.setVelocity(0);
        
    }
    protected  void          setFlywheelVelocity     ( double speed                     ) {
      // Set Velocity of the Flywheel
        FlywheelMotor.setVelocity( speed * flywheelDirection.value * TPSPerRPM );
        
    }
    protected  double        getFlywheelVelocity     (                                  ) {
      // Set Velocity of the Flywheel
        return FlywheelMotor.getVelocity();
        
  }
    protected  void          doTelemetry             ( TelemetryManager panelsTelemetry ) {
      // Preform Telemetry for Flywheel
        panelsTelemetry.debug("Current Flywheel RPM: ",
          getFlywheelVelocity() / TPSPerRPM
        );
        panelsTelemetry.addLine("");
        
    }
    
}