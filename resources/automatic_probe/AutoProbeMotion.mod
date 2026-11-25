%%%
  VERSION:1
  LANGUAGE:ENGLISH
%%%

MODULE AutoProbeMotion
    ! Load in T_ROB1; load AutoProbeComm in a separate NORMAL task.
    ! Requires PC Interface and Multitasking. Coordinates/speeds are mm/mm/s.
    ! apTool must contain the real probe TCP estimate AND correct load data.
    ! Both calibration stages must use the same apTool and fixed external axes.
    ! Set all external axes stationary before starting; plans use robot base.
    ! Set apWobj.uframe to worldFromRobotBase (mm); oframe stays identity.
    ! Identity apWobj is valid only when robot base coincides with world.
    ! Deactivate any active program displacement before calibration (PDispOff).
    ! Sensor results are STOPPED positions, not hardware edge-latched positions.
    ! Error 201: DI active before search; 204: stopped; 206: no contact.
    ! Other positive errors are the original RAPID ERRNO.

    PERS num apSession:=0;
    PERS num apCount:=0;
    PERS num apFast:=30;
    PERS num apTouch:=3;
    PERS num apLevel:=1;
    PERS string apSignal:="cetou";
    PERS bool apCommitted:=FALSE;
    PERS bool apRunRequested:=FALSE;
    PERS bool apActive:=FALSE;
    PERS bool apStopRequested:=FALSE;
    PERS bool apReady:=FALSE;
    PERS num apState:=0;
    PERS num apIndex:=0;
    PERS num apHits:=0;
    PERS num apFailed:=0;
    PERS num apError:=0;
    PERS robtarget apPre{99};
    PERS robtarget apApproach{99};
    PERS robtarget apEnd{99};
    PERS robtarget apHit{99};
    PERS bool apHitValid{99};
    PERS robtarget apCurrent:=[[0,0,0],[1,0,0,0],[0,0,0,0],[9E9,9E9,9E9,9E9,9E9,9E9]];
    PERS bool apCurrentValid:=FALSE;
    PERS num apToolRevision:=0;
    PERS num apCurrentToolRevision:=-1;
    PERS tooldata apTool:=[TRUE,[[0,0,0],[1,0,0,0]],[1,[0,0,0],[1,0,0,0],0,0,0]];

    LOCAL PERS tooldata currentToolSnapshot:=[TRUE,[[0,0,0],[1,0,0,0]],[1,[0,0,0],[1,0,0,0],0,0,0]];
    LOCAL PERS wobjdata apWobj:=[FALSE,TRUE,"",[[0,0,0],[1,0,0,0]],[[0,0,0],[1,0,0,0]]];
    LOCAL VAR signaldi probeDI;
    LOCAL VAR intnum stopInterrupt;
    LOCAL VAR intnum hitInterrupt;
    LOCAL VAR errnum stopError:=-1;
    LOCAL VAR errnum hitError:=-1;
    LOCAL VAR bool hitArmed:=FALSE;
    LOCAL VAR bool hitTriggered:=FALSE;
    LOCAL VAR bool stoppedCaught:=FALSE;
    LOCAL VAR bool recovering:=FALSE;
    LOCAL VAR speeddata fastSpeed:=[30,20,30,20];
    LOCAL VAR speeddata touchSpeed:=[3,10,3,10];

    PROC main()
        apReady:=FALSE;
        apActive:=FALSE;
        apRunRequested:=FALSE;
        apCommitted:=FALSE;
        apStopRequested:=FALSE;
        apState:=0;
        apError:=0;
        apCurrentValid:=FALSE;
        recovering:=FALSE;
        BookErrNo stopError;
        BookErrNo hitError;
        CONNECT stopInterrupt WITH StopTrap;
        IPers apStopRequested,stopInterrupt;
        apReady:=TRUE;
        WHILE TRUE DO
            IF apRunRequested THEN
                ExecutePlan;
            ELSE
                CaptureCurrent;
            ENDIF
            WaitTime 0.02;
        ENDWHILE
    ENDPROC

    PROC ExecutePlan()
        VAR bool ok;
        apActive:=TRUE;
        apRunRequested:=FALSE;
        apState:=1;
        apIndex:=1;
        stoppedCaught:=FALSE;
        recovering:=FALSE;
        ok:=RunPlan();
        WaitRob\ZeroSpeed;
        CaptureCurrent;
        IF apStopRequested OR stoppedCaught THEN
            apState:=4;
            apError:=204;
        ELSEIF ok THEN
            apState:=2;
            apError:=0;
        ELSE
            apState:=3;
        ENDIF
        apActive:=FALSE;
        apCommitted:=FALSE;
    ERROR (stopError)
        ! This recovery point covers the whole active interval, including
        ! the instructions after RunPlan has returned and before publication.
        recovering:=TRUE;
        IF hitArmed THEN
            IDelete hitInterrupt;
            hitArmed:=FALSE;
        ENDIF
        StopMove\Quick;
        WaitRob\ZeroSpeed;
        ClearPath;
        apFailed:=apIndex;
        IF apStopRequested OR stoppedCaught THEN
            apError:=204;
            apState:=4;
        ELSE
            apError:=Abs(ERRNO);
            apState:=3;
        ENDIF
        CaptureCurrent;
        apRunRequested:=FALSE;
        apCommitted:=FALSE;
        apActive:=FALSE;
        recovering:=FALSE;
        RETURN;
    ENDPROC

    PROC CaptureCurrent()
        VAR num revision;
        VAR robtarget current;
        revision:=apToolRevision;
        currentToolSnapshot:=apTool;
        current:=CRobT(\Tool:=currentToolSnapshot \WObj:=apWobj);
        IF revision=apToolRevision THEN
            apCurrent:=current;
            apCurrentToolRevision:=revision;
            apCurrentValid:=TRUE;
        ELSE
            apCurrentValid:=FALSE;
        ENDIF
    ERROR
        apCurrentValid:=FALSE;
        RETURN;
    ENDPROC

    PROC RequireRunning()
        IF apStopRequested THEN
            RAISE stopError;
        ENDIF
    ERROR
        RAISE;
    ENDPROC

    FUNC bool ProbeOn()
        RETURN DInput(probeDI)=apLevel;
    ERROR
        RAISE;
    ENDFUNC

    PROC MoveTo(robtarget target)
        RequireRunning;
        MoveL target,fastSpeed,fine,apTool \WObj:=apWobj;
        RequireRunning;
    ERROR
        RAISE;
    ENDPROC

    FUNC bool RunPlan()
        VAR num i;
        VAR robtarget initialLift;
        VAR string signalName;
        IF apStopRequested THEN
            apError:=204;
            RETURN FALSE;
        ENDIF
        signalName:=apSignal;
        AliasIO signalName,probeDI;
        fastSpeed.v_tcp:=apFast;
        fastSpeed.v_leax:=apFast;
        touchSpeed.v_tcp:=apTouch;
        touchSpeed.v_leax:=apTouch;
        ConfJ \Off;
        ConfL \Off;
        ! A new explicit RUN may restart after an earlier StopMove/ClearPath.
        StartMove;
        IF ProbeOn() THEN
            apError:=201;
            apFailed:=1;
            RETURN FALSE;
        ENDIF
        ! Keep the current orientation and rise vertically before the first
        ! lateral transfer. A direct diagonal from a low start can cut a fixture.
        initialLift:=CRobT(\Tool:=apTool \WObj:=apWobj);
        IF initialLift.trans.z<apPre{1}.trans.z THEN
            initialLift.trans.z:=apPre{1}.trans.z;
            MoveTo initialLift;
        ENDIF
        FOR i FROM 1 TO apCount DO
            apIndex:=i;
            RequireRunning;
            IF ProbeOn() THEN
                apError:=201;
                apFailed:=i;
                RETURN FALSE;
            ENDIF
            MoveTo apPre{i};
            IF ProbeOn() THEN
                apError:=201;
                apFailed:=i;
                RETURN FALSE;
            ENDIF
            MoveTo apApproach{i};
            IF ProbeOn() THEN
                apError:=201;
                apFailed:=i;
                RETURN FALSE;
            ENDIF
            IF SearchPoint(i)=FALSE THEN
                apFailed:=i;
                RETURN FALSE;
            ENDIF
            ! Retrace the search line before rising to the explicit safe pre.
            MoveTo apApproach{i};
            MoveTo apPre{i};
        ENDFOR
        RETURN TRUE;
    ERROR
        RAISE;
    ENDFUNC

    FUNC bool SearchPoint(num i)
        RequireRunning;
        IF ProbeOn() THEN
            apError:=201;
            RETURN FALSE;
        ENDIF
        hitTriggered:=FALSE;
        ! Publish the connection flag before an interrupt can long-jump.
        IDisable;
        CONNECT hitInterrupt WITH HitTrap;
        hitArmed:=TRUE;
        ISignalDI \Single,probeDI,apLevel,hitInterrupt;
        IEnable;
        RequireRunning;
        ! ISignalDI is edge-triggered: an already-active DI is not a hit.
        IF ProbeOn() THEN
            IDelete hitInterrupt;
            hitArmed:=FALSE;
            apError:=201;
            RETURN FALSE;
        ENDIF
        WaitRob\InPos;
        MoveL apEnd{i},touchSpeed,fine,apTool \WObj:=apWobj;
        WaitRob\InPos;
        IDelete hitInterrupt;
        hitArmed:=FALSE;
        RequireRunning;
        IF hitTriggered THEN
            RETURN TRUE;
        ENDIF
        apError:=206;
        RETURN FALSE;
    ERROR (hitError)
        IF hitArmed THEN
            IDelete hitInterrupt;
            hitArmed:=FALSE;
        ENDIF
        IEnable;
        IF ERRNO=hitError AND hitTriggered AND apStopRequested=FALSE THEN
            ! The long jump has undone the interrupted MoveL. ClearPath alone
            ! cannot release a blocked move or WaitRob InPos instruction.
            ClearPath;
            StartMove;
            RETURN TRUE;
        ENDIF
        RAISE;
    ENDFUNC

    TRAP HitTrap
        StopMove\Quick;
        WaitRob\ZeroSpeed;
        IF apStopRequested THEN
            stoppedCaught:=TRUE;
            RAISE stopError;
        ENDIF
        IF hitTriggered=FALSE THEN
            apHit{apIndex}:=CRobT(\Tool:=apTool \WObj:=apWobj);
            apHitValid{apIndex}:=TRUE;
            apHits:=apHits+1;
            hitTriggered:=TRUE;
        ENDIF
        IF apStopRequested THEN
            stoppedCaught:=TRUE;
            RAISE stopError;
        ENDIF
        RAISE hitError;
    ERROR
        RAISE;
    ENDTRAP

    TRAP StopTrap
        IF apStopRequested=FALSE THEN
            RETURN;
        ENDIF
        StopMove\Quick;
        WaitRob\ZeroSpeed;
        ClearPath;
        stoppedCaught:=TRUE;
        IF apActive THEN
            IF recovering=FALSE THEN
                RAISE stopError;
            ENDIF
        ELSE
            apRunRequested:=FALSE;
            apState:=4;
            apError:=204;
        ENDIF
    ERROR
        RAISE;
    ENDTRAP
ENDMODULE
