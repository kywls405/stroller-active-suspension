#include "fault.h"

static volatile uint32_t fault_flags;
static volatile FaultFlag last_fault;

void Fault_Init(void)
{
  fault_flags = 0U;
  last_fault = FAULT_NONE;
}

void Fault_Set(FaultFlag fault)
{
  fault_flags |= (uint32_t)fault;
  if (fault != FAULT_NONE)
  {
    last_fault = fault;
  }
}

void Fault_Clear(FaultFlag fault)
{
  fault_flags &= ~((uint32_t)fault);
}

void Fault_ClearAll(void)
{
  fault_flags = 0U;
  last_fault = FAULT_NONE;
}

uint32_t Fault_GetFlags(void)
{
  return fault_flags;
}

uint16_t Fault_GetTelemetryFlags(void)
{
  return (uint16_t)fault_flags;
}

FaultFlag Fault_GetLast(void)
{
  return last_fault;
}

bool Fault_HasAny(void)
{
  return fault_flags != 0U;
}

bool Fault_HasCritical(void)
{
  return (fault_flags & FAULT_CRITICAL_MASK) != 0U;
}
