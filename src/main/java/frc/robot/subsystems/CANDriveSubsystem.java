// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
// import com.kauailabs.navx.frc.AHRS;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.drive.MecanumDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import static frc.robot.Constants.DriveConstants.*;


public class CANDriveSubsystem extends SubsystemBase {
  private final SparkMax frontLeft;
  private final SparkMax backleft;
  private final SparkMax frontRight;
  private final SparkMax backRight;

  private final SparkMaxConfig frontLeftConfig;
  private final SparkMaxConfig backleftConfig;
  private final SparkMaxConfig frontRightConfig;
  private final SparkMaxConfig backRightConfig;

  private final AHRS navX;

  private final MecanumDrive drive;

  public CANDriveSubsystem() {

    if (USE_NAVX){
      navX = new AHRS(NavXComType.kMXP_SPI);
      navX.zeroYaw();
    }
    else {
      navX=null;
    }
    


    // create brushed motors for drive
    frontLeft = new SparkMax(FRONT_LEFT_ID, MotorType.kBrushed);
    backleft = new SparkMax(BACK_LEFT_ID, MotorType.kBrushed);
    frontRight = new SparkMax(FRONT_RIGHT_ID, MotorType.kBrushed);
    backRight = new SparkMax(BACK_RIGHT_ID, MotorType.kBrushed);

    

    // Set can timeout. Because this project only sets parameters once on
    // construction, the timeout can be long without blocking robot operation. Code
    // which sets or gets parameters during operation may need a shorter timeout.
    frontLeft .setCANTimeout(250);
    backleft  .setCANTimeout(250);
    frontRight.setCANTimeout(250);
    backRight .setCANTimeout(250);


    frontLeftConfig  = new SparkMaxConfig();
    backleftConfig   = new SparkMaxConfig();
    frontRightConfig = new SparkMaxConfig();
    backRightConfig  = new SparkMaxConfig();

    // Create the configuration to apply to motors. Voltage compensation
    // helps the robot perform more similarly on different
    // battery voltages (at the cost of a little bit of top speed on a fully charged
    // battery). The current limit helps prevent tripping
    // breakers.    

    frontLeftConfig  .voltageCompensation(12);
    backleftConfig   .voltageCompensation(12);
    frontRightConfig .voltageCompensation(12);
    backRightConfig  .voltageCompensation(12);

    frontLeftConfig  .smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);
    backleftConfig   .smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);
    frontRightConfig .smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);
    backRightConfig  .smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);
    

    // Set configuration to follow each leader and then apply it to corresponding
    // follower. Resetting in case a new controller is swapped
    // in and persisting in case of a controller reset due to breaker trip


    // i hope i inverted these correctly
    frontLeftConfig  .inverted(true);
    backleftConfig   .inverted(true);
    frontRightConfig .inverted(false);
    backRightConfig  .inverted(false);

    frontLeft  .configure(frontLeftConfig , com.revrobotics.ResetMode.kResetSafeParameters, com.revrobotics.PersistMode.kPersistParameters);    
    backleft   .configure(backleftConfig  , com.revrobotics.ResetMode.kResetSafeParameters, com.revrobotics.PersistMode.kPersistParameters);
    frontRight .configure(frontRightConfig, com.revrobotics.ResetMode.kResetSafeParameters, com.revrobotics.PersistMode.kPersistParameters);
    backRight  .configure(backRightConfig , com.revrobotics.ResetMode.kResetSafeParameters, com.revrobotics.PersistMode.kPersistParameters);
     


    // set up MecanumDrive drive class
    drive = new MecanumDrive(frontLeft, backleft, frontRight, backRight);
  }

  @Override
  public void periodic() {
  }

  public void driveCartesian(double xSpeed, double ySpeed, double zRotation) {
    

  }

  @SuppressWarnings("unused")
  public void driveCartesian(double xSpeed, double ySpeed, double zRotation, boolean useNavX){
    if (USE_NAVX && navX.isConnected()){
      drive.driveCartesian(xSpeed, ySpeed, zRotation, Rotation2d.fromDegrees(navX.getAngle()));
    } else {
      drive.driveCartesian(xSpeed, ySpeed, zRotation);
    }
  }

  @SuppressWarnings("unused")
  public void resetYaw(){
    if (USE_NAVX && navX.isConnected()){
      navX.zeroYaw();
    }
  }

  @SuppressWarnings("unused")
  public double getYaw(){
    if (USE_NAVX && navX.isConnected()){
      return navX.getAngle();
    }
    return 0.0;

  }
}
