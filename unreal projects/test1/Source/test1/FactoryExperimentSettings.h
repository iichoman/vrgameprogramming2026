#pragma once
#include "FactoryChaosSimulation.h"

void ApplyFactoryContactMaterial(AFactoryPhysicsBody& Body,double Friction,double Restitution);

struct FFactoryExperimentParameter
{
    const TCHAR* Key;
    const TCHAR* Label;
    double UFactoryChaosSimulation::*Member;
    double Min,Max;
};
inline const TArray<FFactoryExperimentParameter>& FactoryExperimentParameters()
{
    static const TArray<FFactoryExperimentParameter> Values={
        {TEXT("chassis_mass_kg"),TEXT("빈 차체 질량 (kg)"),&UFactoryChaosSimulation::ChassisMassKg,1,5000},
        {TEXT("carriage_mass_kg"),TEXT("운반대 질량 (kg)"),&UFactoryChaosSimulation::CarriageMassKg,1,5000},
        {TEXT("transport_force_n"),TEXT("차체 모터 최대 힘 (N)"),&UFactoryChaosSimulation::MotorForceLimitN,1,100000},
        {TEXT("transport_speed_m_s"),TEXT("차체 이송 목표 최고속도 (m/s)"),&UFactoryChaosSimulation::CruiseSpeedMps,.01,2},
        {TEXT("contact_friction"),TEXT("차체·부품·운반대 접촉 마찰계수"),&UFactoryChaosSimulation::ContactFriction,0,2},
        {TEXT("contact_restitution"),TEXT("차체·부품·운반대 반발계수"),&UFactoryChaosSimulation::ContactRestitution,0,1},
        {TEXT("grip_capacity_n"),TEXT("기계식 파지 기준 용량 (N)"),&UFactoryChaosSimulation::MechanicalGripCapacityN,0,10000},
        {TEXT("vacuum_pa"),TEXT("공급 진공 차압 (Pa)"),&UFactoryChaosSimulation::VacuumPressurePa,0,100000},
        {TEXT("vacuum_leak_pa_s"),TEXT("진공 누설 (Pa/s)"),&UFactoryChaosSimulation::VacuumLeakPerSecond,0,10000},
        {TEXT("sensor_period_s"),TEXT("센서 표본 간격 (s)"),&UFactoryChaosSimulation::SamplePeriod,.005,1},
        {TEXT("sensor_max_age_s"),TEXT("센서 표본 유효시간 (s)"),&UFactoryChaosSimulation::MaxSampleAge,.005,2}
    };
    return Values;
}
