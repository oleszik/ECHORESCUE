import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15
Rectangle {
 id:panel; width:330;height:700;color:"#101923"
 property var sample:({})
 property double now:Date.now()/1000
 Connections {target:_EchoMissionView;function onTelemetryChanged(){try{panel.sample=JSON.parse(_EchoMissionView.telemetry)}catch(e){};map.requestPaint()}}
 Timer {interval:500;running:true;repeat:true;onTriggered:panel.now=Date.now()/1000}
 component Toggle: CheckBox {
  id:check
  padding:0;implicitHeight:25;spacing:5;font.pixelSize:12
  indicator:Rectangle{implicitWidth:17;implicitHeight:17;y:(parent.height-height)/2;color:check.checked?"#169bc3":"#132330";border.color:"#8ca8bf";Text{anchors.centerIn:parent;text:check.checked?"✓":"";color:"white"}}
  contentItem:Text{text:check.text;color:"#d8e7f4";font:check.font;leftPadding:23;verticalAlignment:Text.AlignVCenter}
 }
 ScrollView {anchors.fill:parent;anchors.margins:12;contentWidth:availableWidth
  Column {width:parent.width;spacing:10
   Text{text:"SEARCH + RETURN · NATIVE GAZEBO";color:"#eaf4ff";font.bold:true;font.pixelSize:14}
   Text{width:parent.width;wrapMode:Text.WordWrap;color:"#66e1bd";font.pixelSize:13;text:panel.sample.phase==="inspection"?"MISSION COMPLETE · paused for inspection":panel.sample.phase==="initializing"?"Preparing measured telemetry…":panel.now-(panel.sample.wall_time||0)>3?"Waiting for telemetry · last snapshot retained":"LIVE · "+(panel.sample.mission_phase||"outbound").toUpperCase()}
   Text{width:parent.width;wrapMode:Text.WordWrap;color:"#b9cbdc";font.pixelSize:12;text:"Scene: "+(panel.sample.family||"—")+"\nSafety: "+(panel.sample.safety_mode||"—")+" · recovery: "+(panel.sample.recovery_mode||"—")+"\nLiDAR age: "+((panel.sample.sensor_age_s||0)*1000).toFixed(0)+" ms\nBeacon: "+(panel.sample.beacon_found?"confirmed":"not confirmed")+"\nTarget: "+(["return","settle","hold","complete"].indexOf(panel.sample.mission_phase)>=0?"HOME":"SEARCH AREA")}
   Text{width:parent.width;wrapMode:Text.WordWrap;color:"#f3ce65";font.pixelSize:11;text:"Yellow: route · cyan: trail\nOrange: LiDAR · violet: acoustic\nGreen: current navigation goal"}
   Row {spacing:10
    Toggle{text:"Route";checked:true;onToggled:_EchoMissionView.showRoute=checked}
    Toggle{text:"Trail";checked:true;onToggled:_EchoMissionView.showTrail=checked}
    Toggle{text:"Sensors";checked:true;onToggled:_EchoMissionView.showLidar=checked}
   }
   Text{text:"Measured returns + planned route · world XY";color:"#eaf4ff";font.pixelSize:12;font.bold:true}
   Canvas {id:map;width:parent.width;height:260
    onPaint:{var c=getContext("2d"),w=width,h=height;c.fillStyle="#08111a";c.fillRect(0,0,w,h);var u=Math.min(w,h)/12,ox=(w-10*u)/2,oy=(h-10*u)/2;
     function X(p){return ox+p[0]*u}function Y(p){return oy+(10-p[1])*u}
     c.strokeStyle="#294051";c.lineWidth=1;for(var k=0;k<=10;k+=2){c.beginPath();c.moveTo(ox+k*u,oy);c.lineTo(ox+k*u,oy+10*u);c.stroke();c.beginPath();c.moveTo(ox,oy+k*u);c.lineTo(ox+10*u,oy+k*u);c.stroke()}
     function dots(ps,color,r){c.fillStyle=color;for(var i=0;i<ps.length;i++){c.beginPath();c.arc(X(ps[i]),Y(ps[i]),r,0,Math.PI*2);c.fill()}}
     function line(ps,color){if(!ps.length)return;c.strokeStyle=color;c.lineWidth=2;c.beginPath();c.moveTo(X(ps[0]),Y(ps[0]));for(var i=1;i<ps.length;i++)c.lineTo(X(ps[i]),Y(ps[i]));c.stroke()}
     dots(panel.sample.lidar_world||[],"#ffad59",1.2);dots(panel.sample.acoustic_world||[],"#cba6ff",1.6);line(panel.sample.trail||[],"#2edbe8");line(panel.sample.route||[],"#fff05a");if(panel.sample.goal)dots([panel.sample.goal],"#43e47b",4);if(panel.sample.position)dots([panel.sample.position],"#ffffff",4)
    }
   }
   Text{width:parent.width;wrapMode:Text.WordWrap;color:"#9cb1c6";font.pixelSize:11;text:"The overlay uses measured returns and the requested route. Scene geometry is for viewing; controller input is unchanged."}
   Text{width:parent.width;wrapMode:Text.WordWrap;color:"#9cb1c6";font.pixelSize:11;text:"During a run, closing this window cancels it. After completion, the scene stays paused. Use Close Gazebo view in the dashboard to release the job."}
  }
 }
}
