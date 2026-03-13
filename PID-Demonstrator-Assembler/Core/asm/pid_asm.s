        AREA |.text|, CODE, READONLY
        THUMB

        EXPORT  CalculateP          ; int32_t CalculateP(int32_t Kp, int32_t fError)
        EXPORT  CalculateI          ; int32_t CalculateI(int32_t fError, int32_t dt, int32_t Ki, int32_t *integral)
        EXPORT  AntiWindup          ; int32_t AntiWindup(int32_t i, int32_t max, int32_t min)
        EXPORT  CalculateD          ; int32_t CalculateD(int32_t fError_i, int32_t fLastError_i, int32_t inv_dt_q30, int32_t Kd_i)

; R0=Kp, R1=fError  -> R0 = Kp * fError
CalculateP PROC
        MUL     R0, R0, R1
        BX      LR
        ENDP

; R0=fError, R1=dt, R2=Ki, R3=&integral
; *integral += fError*dt; return *integral * Ki
CalculateI PROC
        MUL     R12, R0, R1
        LDR     R0, [R3]
        ADD     R0, R0, R12
        STR     R0, [R3]
        MUL     R0, R0, R2
        BX      LR
        ENDP

; R0=i, R1=max, R2=min -> clamp(i, min, max)
AntiWindup PROC
        CMP     R0, R1
        BGT     aw_setmax
        CMP     R0, R2
        BLT     aw_setmin
        BX      LR
aw_setmax
        MOV     R0, R1
        BX      LR
aw_setmin
        MOV     R0, R2
        BX      LR
        ENDP

; R0=err, R1=last, R2=inv_dt_q30, R3=Kd
; return (((err-last)*inv_dt_q30)>>30) * Kd
CalculateD PROC
        SUB     R12, R0, R1
        SMULL   R0, R1, R12, R2
        LSL     R12, R1, #2
        ORR     R12, R12, R0, LSR #30
        MUL     R0, R12, R3
        BX      LR
        ENDP

        END
