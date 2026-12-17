package org.firstinspires.ftc.teamcode.team22258.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.team22258.teamcode.classes.OTKFLYWHEEL;
import org.firstinspires.ftc.teamcode.team22258.teamcode.classes.OTKGATE;
import org.firstinspires.ftc.teamcode.team22258.teamcode.classes.OPMODECORE;

@Autonomous(name = "Opmode (Auto, Firing)")
@Configurable
public class opmode_Auto_Firing extends OPMODECORE {
  // Robot-Controlled Opmode
  
  // Definitions
    public static double
      Head0 = 0., Side0 = .8, Turn0 = 0., Time0 = 1. ,
      Head1 =-1., Side1 = 0., Turn1 = 0., Time1 = 1.3,
      Head2 = 5., Side2 = 5., Turn2 = 0., Time2 = .3 ,
      Head3 =-5., Side3 = 5., Turn3 = 0., Time3 = .5 ;
    
  // Functions
    protected void RUN  (                                                ) {
      // Run Opmode
        Flywheel   .setFlywheelState   ( OTKFLYWHEEL.FlywheelState .MIN    );
                                   cont(                   2.      );
        Gate       .setGatePosition    ( OTKGATE.GatePosition      .OPENED );
        Intake     .setIntakeMotorPower(                           -0.5    );
                                   cont(                   4.      );
        Drive.Run(Head0, Side0, Turn0, rIMU.getYawRadians() ); cont(Time0  );
        Drive.Run(Head1, Side1, Turn1, rIMU.getYawRadians() ); cont(Time1  );
        Drive.Run(Head2, Side2, Turn2, rIMU.getYawRadians() ); cont(Time2  );
        Drive.Run(Head3, Side3, Turn3, rIMU.getYawRadians() ); cont(Time3  );
        
    }
    private   void cont ( double seconds                                 ) {
      //continue with current (time in seconds)
        doTelemetry ();
        long milliseconds = (long) (1000 * seconds);
        sleep( milliseconds );
        doTelemetry ();
        Drive    .LoopEnd();
        Flywheel .setFlywheelState(OTKFLYWHEEL.FlywheelState.OFF);
        Intake   .setIntakeMotorPower(0.);
        
    }
    
}