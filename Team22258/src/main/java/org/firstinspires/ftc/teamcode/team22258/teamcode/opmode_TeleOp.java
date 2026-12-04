package org.firstinspires.ftc.teamcode.team22258.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.team22258.teamcode.classes.FLYWHEEL;
import org.firstinspires.ftc.teamcode.team22258.teamcode.classes.OTKFLYWHEEL;
import org.firstinspires.ftc.teamcode.team22258.teamcode.classes.OTKGATE;
import org.firstinspires.ftc.teamcode.team22258.teamcode.classes.OPMODECORE;

import com.bylazar.configurables.annotations.Configurable;

@TeleOp(name = "Opmode (TeleOp)")
@Configurable
public class opmode_TeleOp extends OPMODECORE {
  //Driver-Controlled Opmode
  
  // Primary Functions
    protected void RUN         () {
      // Run Opmode
      OnStart ();
      OnLoop  ();
      OnStop  ();
      
    }
    private   void OnStart     () {
      // On START
      
      //Limelight
      /*Limelight.Start();*/
      
    }
    private   void OnLoop      () {
      //Looped Code
        while (opModeIsActive()) {
          Inputs();
          doTelemetry();
          LoopEnd();
        }
        
    }
    private   void OnStop      () {
      //Run On STOP
      
      //Limelight
      /*Limelight.Stop();*/
        
    }
    
  // Secondary Functions
    private   void Inputs      () {
      // Inputs Code
      
      // rIMU
        if (gamepad1.start) {rIMU.resetYaw();} // Reset Robot Rotation Value
        
      // Drive
        Drive.fieldCentric = gamepad1.bWasPressed() == (!Drive.fieldCentric); // Field-Centrism Toggle
        Drive.Run  (
          (-gamepad1.left_stick_y), //iHead
          (gamepad1.left_stick_x) , //iSide
          /*(Limelight.getTargetLock() != LIMELIGHT.TargetLock .OFF )? (Limelight.getPowTurn()):*/
          (gamepad1.right_stick_x), //iTurn
          (rIMU.getYawRadians())
        );
        
      // Intake
        Intake.setIntakeMotorPower(gamepad2.right_trigger - gamepad2.left_trigger);
        
      // Gate
        if ( gamepad2 .rightBumperWasPressed() ) {
          switch ( Gate.getGatePosition() ) {
            case OPEN   : Gate.setGatePosition( OTKGATE.GatePosition .CLOSED ); break;
            case CLOSED : Gate.setGatePosition( OTKGATE.GatePosition .OPEN   ); break;
          }
        }
        
      // Outtake Flywheel
             if ( gamepad2.x || gamepad2.a    ) { Flywheel.setFlywheelState(OTKFLYWHEEL.FlywheelState.OFF ) ;}
        else if ( gamepad2.b                  ) { Flywheel.setFlywheelState(OTKFLYWHEEL.FlywheelState.MIN ) ;}
        else if ( gamepad2.y                  ) { Flywheel.setFlywheelState(OTKFLYWHEEL.FlywheelState.MAX ) ;}
        if ( gamepad2.leftBumperWasPressed()  ) {
          switch ( Flywheel.flywheelDirection ) {
            case FORWARDS: Flywheel.flywheelDirection = FLYWHEEL.FlywheelDirection.REVERSED; break;
            case REVERSED: Flywheel.flywheelDirection = FLYWHEEL.FlywheelDirection.FORWARDS; break;
          }
        }
        
      // Limelight
      /*Limelight.Run(gamepad1, telemetry);*/
        
      // GoBilda RGB indicator light, PWM values from GoBilda product page
      /*if(indicatorLight != null) {
          if (Limelight.getTargetLock() == LIMELIGHT.TargetLock.OFF) {
              indicatorLight.setPosition(0.0);
          } else if (Limelight.getTargetLock() == LIMELIGHT.TargetLock.BLUE) {
              indicatorLight.setPosition(0.611);
          } else if (Limelight.getTargetLock() == LIMELIGHT.TargetLock.RED) {
              indicatorLight.setPosition(0.29);
          }
        }*/
  }
    private   void LoopEnd     () {
      //Loop End Code
      
      // Zero Values
        Drive.LoopEnd();
        //Limelight.setPowTurn(0);
        Flywheel.setFlywheelState(OTKFLYWHEEL.FlywheelState.OFF);
        Intake  .setIntakeMotorPower(0.);
        
    }
    
}