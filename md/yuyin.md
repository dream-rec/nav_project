导航语音接口协议以及业务要求
    topic	content	说明
语音->导航	/agent/pubcmd	stop	停止导航
语音->导航	/agent/pubcmd	forward	前进
语音->导航	/agent/pubcmd	backward	后退
语音->导航	/agent/pubcmd	left	向左移动
语音->导航	/agent/pubcmd	right	向右移动
语音->导航	/agent/pubcmd	turnleft	向左转动
语音->导航	/agent/pubcmd	turnright	向右转动
语音->导航	/agent/pubcmd	goto_toilet	前往厕所
语音->导航	/agent/pubcmd	goto_elevator	前往电梯间
语音->导航	/agent/pubcmd	start_guiding/continue_guiding	开始导航/继续导航
语音->导航	/agent/pubcmd	goto_speech_station	前往语音大模型展台
语音->导航	/agent/pubcmd	goto_agent_station	前往智能体体验区
语音->导航	/agent/pubcmd	goto_junchen_station	观看君臣视频
语音->导航	/agent/pubcmd	goto_security_station	前往安全治理平台
语音->导航	/agent/pubcmd	goto_underwater_station	前往水下平台
语音->导航	/agent/pubcmd	goto_riverside_station	前往江景平台
语音->导航	/agent/pubcmd	where	目前所在位置
导航->语音	/agent/nav_point	position1	
导航->语音	/agent/nav_point	position2	
导航->语音	/agent/nav_point	position3	
导航->语音	/agent/nav_point	position4	
导航->语音	/agent/nav_point	position5	
导航->语音	/agent/nav_point	position6	
导航->语音	/agent/cur_position	"具体点位"	机器人具体点位，文本信息