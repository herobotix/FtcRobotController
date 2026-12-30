package org.firstinspires.ftc.teamcode.team22258.teamcode.classes;

// Opmode
  import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

// Panels
  import com.bylazar.configurables.annotations.Configurable;
  import com.bylazar.telemetry.PanelsTelemetry;
  import com.bylazar.telemetry.TelemetryManager;
  
@Configurable
public class OPMODECORE extends LinearOpMode {
  // Opmode Core
  
  // Indicator Light Definition
  /*private Servo indicatorLight;*/
  
  // Definitions
    protected TelemetryManager panelsTelemetry ;
    protected RIMU             rIMU            ;
    protected DRIVE            Drive           ;
    protected INTAKE           Intake          ;
    protected OTKGATE          Gate            ;
    protected OTKFLYWHEEL      Flywheel        ;
  /*protected LIMELIGHT        Limelight       ;*/
  
  // Run Function
    @Override
    public void runOpMode      (                                                ) {
      //Begin
      
      // Init & Wait
        Init        ();
        waitForStart();
        RUN         ();
        
    }
    
  // Main Functions
    protected void Init(                                                ) {
      // Initialization Code
      
      // Telemetry
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        
        panelsTelemetry.debug("Status", "Initialized");
        panelsTelemetry.update(telemetry);
        
      // Map Hardware
        //indicatorLight = hardwareMap.get( Servo   .class, "indicatorLight");
        
      // Classes
        rIMU      = new RIMU()        ;
        rIMU      .Init( hardwareMap );
        Drive     = new DRIVE()       ;
        Drive     .Init( hardwareMap );
        Intake    = new INTAKE()      ;
        Intake    .Init( hardwareMap );
        Gate      = new OTKGATE()     ;
        Gate      .Init( hardwareMap );
        Flywheel  = new OTKFLYWHEEL() ;
        Flywheel  .Init( hardwareMap );
      /*Limelight = new  LIMELIGHT()  ;
        Limelight .Init( hardwareMap );*/
        
    }
    protected void RUN         (                                                ) {
      //Looped Code
        while (opModeIsActive()) {
          doTelemetry();
        }
        
    }
    protected void doTelemetry (                                                ) {
      // Preform Telemetry
      
      // Do Telemetry for Classes
        rIMU      .doTelemetry( panelsTelemetry               );
        Drive     .doTelemetry( panelsTelemetry               );
        Intake    .doTelemetry( panelsTelemetry               );
        Gate      .doTelemetry( panelsTelemetry               );
        Flywheel  .doTelemetry( panelsTelemetry               );
      /*Limelight .doTelemetry( panelsTelemetry, fieldCentric );*/
        
      // Update Telemetry
        panelsTelemetry.update( telemetry );
        
    }
    
}