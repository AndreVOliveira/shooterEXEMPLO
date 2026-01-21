package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;

import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;

public class Shooter extends SubsystemBase{
    
    //criação de motores
    private final SparkMax m_NEO1650 = new SparkMax(0, MotorType.kBrushless);
    private final SparkFlex m_Vortex_Right = new SparkFlex(0, MotorType.kBrushless);
    private final SparkFlex m_Vortex_Left = new SparkFlex(0, MotorType.kBrushless);

    //cria a configuração do NEO VORTEX master
    private final SparkFlexConfig m_Vortex_Config_Master = new SparkFlexConfig();
    //cria a configuração do NEO VORTEX slave
    private final SparkFlexConfig m_Vortex_Config_Slave =  new SparkFlexConfig();
    
    //cria a configuração para o NEO 1650
    private final SparkMaxConfig m_NEO1650_Config = new SparkMaxConfig();

    //criação do controlador de pid
    private final SparkClosedLoopController m_NEO1650_pid = m_NEO1650.getClosedLoopController();


    private double targetPosition = 0.0; 

    //verificação de possibilidades 
    private boolean canShoot;

    //verificações de posição do shooter
    private boolean isInMaxPosition;


    //Váriaveis limelight
    private final NetworkTable limelight = NetworkTableInstance.getDefault().getTable("limelight");
    private final InterpolatingTreeMap <Double, Double> tabelaAngulo = new InterpolatingTreeMap<>(null, null);
    private double distanciaAlvo;



    public Shooter(){

        //unidades encoder absoluto
        tabelaAngulo.put(1.5, 0.12);
        tabelaAngulo.put(2.5, 0.22);
        tabelaAngulo.put(3.5, 0.32);
        tabelaAngulo.put(4.5, 0.42);

        //Afilia os motores NEO VORTEX para seguirem os mesmos comandos
        m_Vortex_Config_Slave.follow(m_Vortex_Left.getDeviceId(), true);

        setup_motorShooter();
        setup_motorAngulo();

        lowerShooter(0.0);
    }

    @Override
    public void periodic(){
        calculateDistance();
        verifyShooter();
    }

    private void setup_motorAngulo(){
        m_NEO1650.clearFaults();

        m_NEO1650_Config
            .inverted(false)
            .smartCurrentLimit(10,20)
            .idleMode(IdleMode.kBrake);

        double kReducao = 100.0;

        m_NEO1650_Config.encoder
            .positionConversionFactor(360)
            .velocityConversionFactor(360);

        //configura o NEO 1650 para utilizar o through bore
        m_NEO1650_Config.closedLoop
            .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
            .pid(1, 0 , 0)
            .outputRange(-0.5, 0.5);

        m_NEO1650_Config.absoluteEncoder
            //through bore escala de rotação
            .positionConversionFactor(360)
            .velocityConversionFactor(360); 
        
        // CONFIGURAÇÃO DO SOFT LIMIT
        m_NEO1650_Config.softLimit
            .forwardSoftLimit(0.5)
            .reverseSoftLimit(0.0)
            .forwardSoftLimitEnabled(true)
            .reverseSoftLimitEnabled(true);

        //
        m_NEO1650_Config.closedLoop.maxMotion
            .cruiseVelocity(1.1)
            .maxAcceleration(0.9);

        m_NEO1650.configure(
            m_NEO1650_Config, 
            ResetMode.kResetSafeParameters, 
            PersistMode.kPersistParameters);
    }

    private void setup_motorShooter(){
        //limpa os faults (falhas) registradas dentro da Spark
        m_Vortex_Left.clearFaults();
        m_Vortex_Right.clearFaults();

        //configura a configuração dos NEO VORTEX
        m_Vortex_Config_Master
            .inverted(false)
            .smartCurrentLimit(15, 20)
            .idleMode(IdleMode.kBrake);
        
        m_Vortex_Config_Slave
            .smartCurrentLimit(15, 20)
            .idleMode(IdleMode.kBrake);

        //valor de redução adicionada aos motores
        double kReducao = 1.0;

        m_Vortex_Config_Master.encoder
            //Converte a posição para a real posição do eixo em relação com a redução do giro do motor
            .positionConversionFactor(1.0/kReducao)
            //Converte a velocidade para a real velocidade do eixo em relação com a redução do giro do motor
            .velocityConversionFactor(1.0/kReducao);

        m_Vortex_Config_Master.closedLoop
            //Diz que a SparkMax vai usar o feedback do motor para cálculos
            .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
            /*
             * 0.5 → P (proporcional)
                -Quanto mais você aumenta, mais rápido o motor reage ao erro.
             * 0 → I (integral)
                -Corrige erros pequenos persistentes (não está sendo usado aqui)
             * 0.002 → D (derivativo)
                -Reduz overshoot e oscilações (sua taxa de correção quando o erro muda rápido)
            */
            .pid(1, 0, 0)
            //Limita a saída máxima e mínima que o PID pode aplicar ao motor.
            .outputRange(-0.5, 0.5);

        m_Vortex_Right.configure(
            m_Vortex_Config_Slave,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters);

        m_Vortex_Left.configure(
            m_Vortex_Config_Master,
            ResetMode.kResetSafeParameters,
            PersistMode.kPersistParameters);
    }

    public void setVortex(double speed){
        m_Vortex_Left.set(speed);
    }

    public void raiseShooter(Double position){
        m_NEO1650_pid.setSetpoint(position, ControlType.kMAXMotionPositionControl);
        targetPosition = position;

        if(m_NEO1650.getAbsoluteEncoder().getPosition() == position){
            setVortex(0.2);
        }
    }
    public void lowerShooter(Double position){
        m_NEO1650_pid.setSetpoint(position, ControlType.kMAXMotionPositionControl);
        targetPosition = position;
    }
    public void shootVortex(){
        if(!canShoot){
            SmartDashboard.putBoolean("Fora do Alvo", canShoot);
            return;
        } else {

        }
    }
    public void calculateDistance(){
        //pega valor da limelight
        double[] position = limelight
            .getEntry("targetpose_cameraspace")
            /* A Limelight entrega 6 valores em relação à AprilTag:
             * Posição:
             * X - posição lateral.
             * Y - posição vertical.
             * Z - posição frontal.
             * Ângulo:
             * Roll - rotação em torno do Eixo X.
             * Pitch - rotação em torno do Eixo Y
             * Yaw - rotação em torno do Eixo Z.
             */
            .getDoubleArray(new double[6]);

        //caso não tenha apriltag detectada
        if (position.length < 6){
            distanciaAlvo = -1;
            return;
        }

        //calculo da distancia
        double y = position[1]; //vertical (m)
        double z = position[2]; //frente (m)

        //teorema de pitagoras
        distanciaAlvo = Math.sqrt(y*y + z*z);

        SmartDashboard.putNumber("Distancia Alvo (m)", distanciaAlvo);

        if (Math.abs(y) > 0.3) {
            canShoot = false;
        return;
}

    }

    public void autoAimShooter(){
        if (distanciaAlvo < 0.5){
            SmartDashboard.putNumber("muito perto", distanciaAlvo);
            return; 
        } else if(distanciaAlvo > 2.0){
            SmartDashboard.putNumber("muito longe", distanciaAlvo);
            return; 
        } else{

        Double anguloSetpoint = tabelaAngulo.get(distanciaAlvo);

        raiseShooter(anguloSetpoint);

        SmartDashboard.putNumber("SetPoint Ângulo do Shooter", anguloSetpoint);
        }
    }

    public void verifyShooter(){

        //calculo de erro angular (Δθ)
        double erro = Math.abs(m_NEO1650.getAbsoluteEncoder().getPosition() - targetPosition);

        double erroMax = 0.05; // limite aceitável
        double taxaAcerto = Math.max(0.0, 1.0 - (erro / erroMax));
        SmartDashboard.putNumber("Taxa de Acerto (%)", taxaAcerto * 100);

        
        canShoot = erro < 0.01;

        SmartDashboard.putBoolean("Shooter Pronto", canShoot);
    }


}

