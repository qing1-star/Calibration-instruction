%%%
  VERSION:1
  LANGUAGE:ENGLISH
%%%

MODULE AutoProbeComm
    ! Load in a separate NORMAL task; no motion instructions belong here.
    ! Change SERVER_IP to this controller's configured IPv4 address.
    ! Configure cetou (hardware) or ceshi (virtual DI) before using SIGNAL.
    ! One client owns the complete BEGIN/upload/COMMIT/RUN transaction.
    ! Session is an integer 1..999999. Max 99 targets, all six fields required.
    ! STOP acknowledges only a request; STATUS state=4/active=0 is stopped.
    ! Tool writes require no active/uploaded plan; load data is edited on robot.
    ! Error 100 bad command/parameter; 102 busy; 103 incomplete; 104 session;
    ! 105 not ready; 106 result absent; 107 tool locked; 108 line too long.

    LOCAL CONST string SERVER_IP:="192.168.0.2";
    LOCAL CONST num SERVER_PORT:=2000;
    PERS num apSession;
    PERS num apCount;
    PERS num apFast;
    PERS num apTouch;
    PERS num apLevel;
    PERS string apSignal;
    PERS bool apCommitted;
    PERS bool apRunRequested;
    PERS bool apActive;
    PERS bool apStopRequested;
    PERS bool apReady;
    PERS num apState;
    PERS num apIndex;
    PERS num apHits;
    PERS num apFailed;
    PERS num apError;
    PERS robtarget apPre{99};
    PERS robtarget apApproach{99};
    PERS robtarget apEnd{99};
    PERS robtarget apHit{99};
    PERS bool apHitValid{99};
    PERS robtarget apCurrent;
    PERS bool apCurrentValid;
    PERS num apToolRevision;
    PERS num apCurrentToolRevision;
    PERS tooldata apTool;

    LOCAL VAR socketdev server;
    LOCAL VAR socketdev client;
    LOCAL VAR bool serverOpen:=FALSE;
    LOCAL VAR bool clientOpen:=FALSE;
    LOCAL VAR bool uploading:=FALSE;
    LOCAL VAR bool fields{99,6};
    LOCAL VAR string chunk:="";
    LOCAL VAR num chunkPos:=1;
    LOCAL VAR errnum parseError:=-1;
    LOCAL VAR robtarget readCurrent;
    LOCAL VAR num readCurrentRevision:=-1;

    PROC main()
        BookErrNo parseError;
        SocketCreate server;
        serverOpen:=TRUE;
        SocketBind server,SERVER_IP,SERVER_PORT;
        SocketListen server;
        WHILE TRUE DO
            AcceptClient;
            IF clientOpen THEN
                ServeClient;
                Disconnect;
            ENDIF
        ENDWHILE
    ENDPROC

    PROC AcceptClient()
        SocketAccept server,client,\Time:=WAIT_MAX;
        clientOpen:=TRUE;
        chunk:="";
        chunkPos:=1;
        uploading:=FALSE;
        readCurrentRevision:=-1;
    ERROR
        clientOpen:=FALSE;
        WaitTime 0.1;
        RETURN;
    ENDPROC

    PROC ServeClient()
        VAR string command;
        VAR string reply;
        SendLine "0:PROBE_V1";
        WHILE clientOpen DO
            command:=ReceiveLine();
            IF command="" THEN
                RETURN;
            ENDIF
            reply:=Handle(command);
            SendLine reply;
        ENDWHILE
    ERROR
        RETURN;
    ENDPROC

    PROC Disconnect()
        ! This remains a request until the motion task publishes stopped.
        IF apActive OR apRunRequested THEN
            apStopRequested:=TRUE;
        ENDIF
        apCommitted:=FALSE;
        uploading:=FALSE;
        IF clientOpen THEN
            SocketClose client;
        ENDIF
        clientOpen:=FALSE;
    ERROR
        clientOpen:=FALSE;
        RETURN;
    ENDPROC

    PROC SendLine(string line)
        SocketSend client,\Str:=(line+"\0D\0A");
    ERROR
        RAISE;
    ENDPROC

    FUNC string ReceiveLine()
        VAR string line;
        VAR string ch;
        VAR bool tooLong;
        line:="";
        tooLong:=FALSE;
        WHILE TRUE DO
            IF chunkPos>StrLen(chunk) THEN
                chunk:="";
                IF apActive OR apRunRequested THEN
                    ! STATUS polling is the execution heartbeat. A dead link
                    ! must not leave a bounded probe plan running unattended.
                    SocketReceive client,\Str:=chunk,\Time:=5;
                ELSE
                    SocketReceive client,\Str:=chunk,\Time:=WAIT_MAX;
                ENDIF
                chunkPos:=1;
                IF StrLen(chunk)=0 THEN
                    RETURN "";
                ENDIF
            ENDIF
            ch:=StrPart(chunk,chunkPos,1);
            chunkPos:=chunkPos+1;
            IF ch="\0A" THEN
                IF tooLong THEN
                    RETURN "LINE_TOO_LONG";
                ENDIF
                IF StrLen(line)>0 THEN
                    RETURN line;
                ENDIF
            ELSEIF ch<>"\0D" THEN
                IF StrLen(line)<80 THEN
                    line:=line+ch;
                ELSE
                    tooLong:=TRUE;
                ENDIF
            ENDIF
        ENDWHILE
    ERROR
        RETURN "";
    ENDFUNC

    FUNC string Token(string line,num wanted)
        VAR num i;
        VAR num tokenIndex;
        VAR num start;
        tokenIndex:=1;
        start:=1;
        FOR i FROM 1 TO StrLen(line)+1 DO
            IF i>StrLen(line) THEN
                IF tokenIndex=wanted THEN
                    IF i=start THEN
                        RETURN "";
                    ENDIF
                    RETURN StrPart(line,start,i-start);
                ENDIF
            ELSEIF StrPart(line,i,1)=":" THEN
                IF tokenIndex=wanted THEN
                    IF i=start THEN
                        RETURN "";
                    ENDIF
                    RETURN StrPart(line,start,i-start);
                ENDIF
                tokenIndex:=tokenIndex+1;
                start:=i+1;
            ENDIF
        ENDFOR
        RETURN "";
    ENDFUNC

    FUNC num TokenCount(string line)
        VAR num i;
        VAR num count;
        count:=1;
        FOR i FROM 1 TO StrLen(line) DO
            IF StrPart(line,i,1)=":" THEN
                count:=count+1;
            ENDIF
        ENDFOR
        RETURN count;
    ENDFUNC

    FUNC num Number(string text)
        VAR num value;
        IF StrLen(text)=0 THEN
            RAISE parseError;
        ENDIF
        IF StrToVal(text,value)=FALSE THEN
            RAISE parseError;
        ENDIF
        RETURN value;
    ERROR
        RAISE;
    ENDFUNC

    FUNC bool Busy()
        RETURN apActive OR apRunRequested;
    ENDFUNC

    FUNC num FieldNo(string name)
        IF name="P" THEN
            RETURN 1;
        ELSEIF name="A" THEN
            RETURN 2;
        ELSEIF name="E" THEN
            RETURN 3;
        ENDIF
        RETURN 0;
    ENDFUNC

    FUNC robtarget GetTarget(num index,num kind)
        IF kind=1 THEN
            RETURN apPre{index};
        ELSEIF kind=2 THEN
            RETURN apApproach{index};
        ENDIF
        RETURN apEnd{index};
    ENDFUNC

    PROC PutTarget(num index,num kind,robtarget target)
        IF kind=1 THEN
            apPre{index}:=target;
        ELSEIF kind=2 THEN
            apApproach{index}:=target;
        ELSE
            apEnd{index}:=target;
        ENDIF
    ENDPROC

    FUNC string F(num value)
        RETURN NumToStr(value,6);
    ENDFUNC

    FUNC string IntString(num value)
        RETURN NumToStr(value,0);
    ENDFUNC

    FUNC string Position(pos p)
        RETURN F(p.x)+":"+F(p.y)+":"+F(p.z);
    ENDFUNC

    FUNC string Rotation(orient q)
        RETURN F(q.q1)+":"+F(q.q2)+":"+F(q.q3)+":"+F(q.q4);
    ENDFUNC

    FUNC string Status()
        VAR string active;
        active:="0";
        IF Busy() THEN
            active:="1";
        ENDIF
        RETURN "0:"+IntString(apState)+":"+IntString(apSession)+":"
            +IntString(apIndex)+":"+IntString(apHits)+":"
            +IntString(apFailed)+":"+IntString(apError)+":"+active;
    ENDFUNC

    FUNC string Handle(string line)
        VAR string command;
        VAR string name;
        VAR num i;
        VAR num j;
        VAR num session;
        VAR num count;
        VAR num fast;
        VAR num touch;
        VAR num level;
        VAR num index;
        VAR num kind;
        VAR num norm;
        VAR num dot;
        VAR pos xyz;
        VAR orient q;
        VAR robtarget target;
        VAR pos delta;
        command:=Token(line,1);
        IF line="PING" THEN
            RETURN "0:PROBE_V1";
        ELSEIF line="STATUS" THEN
            RETURN Status();
        ELSEIF line="STOP" THEN
            apStopRequested:=TRUE;
            apCommitted:=FALSE;
            uploading:=FALSE;
            RETURN "0:STOP_REQUESTED";
        ELSEIF line="LINE_TOO_LONG" THEN
            RETURN "1:108";
        ENDIF
        IF command="GET_TOOL_POS" THEN
            RETURN "0:"+Position(apTool.tframe.trans);
        ELSEIF command="GET_TOOL_Q" THEN
            RETURN "0:"+Rotation(apTool.tframe.rot);
        ELSEIF command="GET_CURRENT_POS" OR command="GET_CURRENT_Q" THEN
            IF Busy() THEN
                RETURN "1:102";
            ENDIF
            IF apCurrentValid=FALSE OR apReady=FALSE OR apCurrentToolRevision<>apToolRevision THEN
                RETURN "1:105";
            ENDIF
            IF command="GET_CURRENT_POS" THEN
                readCurrent:=apCurrent;
                readCurrentRevision:=apCurrentToolRevision;
                IF readCurrentRevision<>apToolRevision THEN
                    RETURN "1:105";
                ENDIF
                RETURN "0:"+Position(readCurrent.trans);
            ENDIF
            IF readCurrentRevision=apToolRevision THEN
                RETURN "0:"+Rotation(readCurrent.rot);
            ENDIF
            RETURN "0:"+Rotation(apCurrent.rot);
        ELSEIF command="HIT_POS" OR command="HIT_Q" THEN
            IF TokenCount(line)<>2 THEN
                RETURN "1:100";
            ENDIF
            index:=Number(Token(line,2));
            IF index<1 OR index>apCount OR index<>Trunc(index) THEN
                RETURN "1:100";
            ENDIF
            IF apHitValid{index}=FALSE THEN
                RETURN "1:106";
            ENDIF
            IF command="HIT_POS" THEN
                RETURN "0:"+IntString(index)+":"+Position(apHit{index}.trans);
            ENDIF
            RETURN "0:"+IntString(index)+":"+Rotation(apHit{index}.rot);
        ENDIF
        IF Busy() THEN
            RETURN "1:102";
        ENDIF
        IF command="SET_TOOL_POS" OR command="SET_TOOL_Q" THEN
            IF uploading OR apCommitted THEN
                RETURN "1:107";
            ENDIF
            IF command="SET_TOOL_POS" THEN
                IF TokenCount(line)<>4 THEN
                    RETURN "1:100";
                ENDIF
                xyz:=[Number(Token(line,2)),Number(Token(line,3)),Number(Token(line,4))];
                apTool.tframe.trans:=xyz;
            ELSE
                IF TokenCount(line)<>5 THEN
                    RETURN "1:100";
                ENDIF
                q:=[Number(Token(line,2)),Number(Token(line,3)),Number(Token(line,4)),Number(Token(line,5))];
                norm:=Sqrt(q.q1*q.q1+q.q2*q.q2+q.q3*q.q3+q.q4*q.q4);
                IF Abs(norm-1)>0.001 THEN
                    RETURN "1:100";
                ENDIF
                q:=[q.q1/norm,q.q2/norm,q.q3/norm,q.q4/norm];
                apTool.tframe.rot:=q;
            ENDIF
            apToolRevision:=apToolRevision+1;
            apCurrentValid:=FALSE;
            readCurrentRevision:=-1;
            RETURN "0:OK";
        ENDIF
        RETURN HandlePlan(line);
    ERROR
        RETURN "1:100";
    ENDFUNC

    FUNC string HandlePlan(string line)
        VAR string command;
        VAR string name;
        VAR num i;
        VAR num j;
        VAR num session;
        VAR num count;
        VAR num fast;
        VAR num touch;
        VAR num level;
        VAR num index;
        VAR num kind;
        VAR num norm;
        VAR num dot;
        VAR pos xyz;
        VAR orient q;
        VAR robtarget target;
        VAR pos delta;
        command:=Token(line,1);
        IF command="BEGIN" THEN
            IF uploading THEN
                RETURN "1:102";
            ENDIF
            IF TokenCount(line)<>6 THEN
                RETURN "1:100";
            ENDIF
            IF apReady=FALSE THEN
                RETURN "1:105";
            ENDIF
            session:=Number(Token(line,2));
            count:=Number(Token(line,3));
            fast:=Number(Token(line,4));
            touch:=Number(Token(line,5));
            level:=Number(Token(line,6));
            IF session<1 OR session>999999 OR session<>Trunc(session) THEN
                RETURN "1:100";
            ENDIF
            IF count<1 OR count>99 OR count<>Trunc(count) THEN
                RETURN "1:100";
            ENDIF
            IF fast<=0 OR fast>100 OR touch<=0 OR touch>10 OR touch>fast THEN
                RETURN "1:100";
            ENDIF
            IF level<>0 AND level<>1 THEN
                RETURN "1:100";
            ENDIF
            apSession:=session;
            apCount:=count;
            apFast:=fast;
            apTouch:=touch;
            apLevel:=level;
            apCommitted:=FALSE;
            apState:=0;
            apIndex:=0;
            apHits:=0;
            apFailed:=0;
            apError:=0;
            apStopRequested:=FALSE;
            apSignal:="";
            FOR i FROM 1 TO 99 DO
                apHitValid{i}:=FALSE;
                FOR j FROM 1 TO 6 DO
                    fields{i,j}:=FALSE;
                ENDFOR
            ENDFOR
            uploading:=TRUE;
            RETURN "0:OK";
        ELSEIF command="SIGNAL" THEN
            IF uploading=FALSE THEN
                RETURN "1:103";
            ENDIF
            name:=Token(line,2);
            IF TokenCount(line)<>2 OR StrLen(name)<1 OR StrLen(name)>32 THEN
                RETURN "1:100";
            ENDIF
            apSignal:=name;
            RETURN "0:OK";
        ELSEIF command="SET_XYZ" OR command="SET_Q" THEN
            IF uploading=FALSE THEN
                RETURN "1:103";
            ENDIF
            index:=Number(Token(line,2));
            kind:=FieldNo(Token(line,3));
            IF index<1 OR index>apCount OR index<>Trunc(index) OR kind=0 THEN
                RETURN "1:100";
            ENDIF
            target:=GetTarget(index,kind);
            IF command="SET_XYZ" THEN
                IF TokenCount(line)<>6 THEN
                    RETURN "1:100";
                ENDIF
                xyz:=[Number(Token(line,4)),Number(Token(line,5)),Number(Token(line,6))];
                target.trans:=xyz;
                fields{index,kind}:=TRUE;
            ELSE
                IF TokenCount(line)<>7 THEN
                    RETURN "1:100";
                ENDIF
                q:=[Number(Token(line,4)),Number(Token(line,5)),Number(Token(line,6)),Number(Token(line,7))];
                norm:=Sqrt(q.q1*q.q1+q.q2*q.q2+q.q3*q.q3+q.q4*q.q4);
                IF Abs(norm-1)>0.001 THEN
                    RETURN "1:100";
                ENDIF
                target.rot:=[q.q1/norm,q.q2/norm,q.q3/norm,q.q4/norm];
                fields{index,kind+3}:=TRUE;
            ENDIF
            target.robconf:=[0,0,0,0];
            target.extax:=[9E9,9E9,9E9,9E9,9E9,9E9];
            PutTarget index,kind,target;
            RETURN "0:OK";
        ELSEIF command="COMMIT" THEN
            IF TokenCount(line)<>2 OR uploading=FALSE THEN
                RETURN "1:103";
            ENDIF
            IF Number(Token(line,2))<>apSession THEN
                RETURN "1:104";
            ENDIF
            IF StrLen(apSignal)=0 THEN
                RETURN "1:103";
            ENDIF
            FOR i FROM 1 TO apCount DO
                FOR j FROM 1 TO 6 DO
                    IF fields{i,j}=FALSE THEN
                        RETURN "1:103";
                    ENDIF
                ENDFOR
                delta:=[apEnd{i}.trans.x-apApproach{i}.trans.x,
                    apEnd{i}.trans.y-apApproach{i}.trans.y,
                    apEnd{i}.trans.z-apApproach{i}.trans.z];
                IF Sqrt(delta.x*delta.x+delta.y*delta.y+delta.z*delta.z)<0.2 THEN
                    RETURN "1:100";
                ENDIF
                dot:=apEnd{i}.rot.q1*apApproach{i}.rot.q1
                    +apEnd{i}.rot.q2*apApproach{i}.rot.q2
                    +apEnd{i}.rot.q3*apApproach{i}.rot.q3
                    +apEnd{i}.rot.q4*apApproach{i}.rot.q4;
                IF Abs(dot)<0.999999 THEN
                    RETURN "1:100";
                ENDIF
                dot:=apPre{i}.rot.q1*apApproach{i}.rot.q1
                    +apPre{i}.rot.q2*apApproach{i}.rot.q2
                    +apPre{i}.rot.q3*apApproach{i}.rot.q3
                    +apPre{i}.rot.q4*apApproach{i}.rot.q4;
                IF Abs(dot)<0.999999 THEN
                    RETURN "1:100";
                ENDIF
                IF Abs(apPre{i}.trans.x-apApproach{i}.trans.x)>0.001
                    OR Abs(apPre{i}.trans.y-apApproach{i}.trans.y)>0.001
                    OR apPre{i}.trans.z<apApproach{i}.trans.z
                    OR Abs(apPre{i}.trans.z-apPre{1}.trans.z)>0.001 THEN
                    RETURN "1:100";
                ENDIF
            ENDFOR
            apCommitted:=TRUE;
            uploading:=FALSE;
            RETURN "0:OK";
        ELSEIF command="RUN" THEN
            IF TokenCount(line)<>2 THEN
                RETURN "1:100";
            ENDIF
            IF Number(Token(line,2))<>apSession THEN
                RETURN "1:104";
            ENDIF
            IF apCommitted=FALSE OR apReady=FALSE THEN
                RETURN "1:103";
            ENDIF
            apStopRequested:=FALSE;
            apState:=1;
            apCurrentValid:=FALSE;
            readCurrentRevision:=-1;
            apRunRequested:=TRUE;
            RETURN "0:RUNNING";
        ENDIF
        RETURN "1:100";
    ERROR
        RETURN "1:100";
    ENDFUNC
ENDMODULE
