import QtQuick 2.15
import QtQuick.Controls 2.15
import QtQuick.Layouts 1.15

Rectangle {
    id: panel
    width: 400; height: 800
    color: "#101923"
    property var sample: ({})
    property double wallNow: Date.now()/1000
    function redraw() { lidar.requestPaint(); localMap.requestPaint() }
    Connections {
        target: _EchoRescueCutaway
        function onTelemetryChanged() {
            try { panel.sample=JSON.parse(_EchoRescueCutaway.telemetry) } catch(e) { }
            panel.redraw()
        }
    }
    Timer { interval: 500; running: true; repeat: true; onTriggered: panel.wallNow=Date.now()/1000 }
    component ViewCheck: CheckBox {
        id: check
        padding: 0; implicitHeight: 26; spacing: 6; font.pixelSize: 12
        indicator: Rectangle {
            implicitWidth: 18; implicitHeight: 18; x: 0; y: (check.height-height)/2
            radius: 3; color: check.checked ? "#169bc3" : "#132330"; border.color: "#8ca8bf"
            Text { anchors.centerIn: parent; text: check.checked ? "✓" : ""; color: "white"; font.pixelSize: 13 }
        }
        contentItem: Text {
            text: check.text; color: "#d8e7f4"; font: check.font
            leftPadding: check.indicator.width+check.spacing; verticalAlignment: Text.AlignVCenter
        }
    }
    ScrollView {
        anchors.fill: parent; anchors.margins: 12
        contentWidth: availableWidth
        Column {
            width: parent.width; spacing: 9
            Text { text: "DRONE PERCEPTION + FLIGHT PLAN"; color: "#eaf4ff"; font.bold: true; font.pixelSize: 15 }
            Text {
                width: parent.width; wrapMode: Text.WordWrap; color: "#9cb1c6"; font.pixelSize: 12
                text: !panel.sample.wall_time ? "Waiting for live sensor data…" :
                    panel.sample.phase==="restarting" ? "Restarting physics — a new sensor map starts each flight" :
                    panel.sample.success ? "Goal reached — next flight starting shortly" :
                    panel.sample.sensor_age_s>(panel.sample.stale_limit_s || .25) ? "LiDAR stale — controller holding" :
                    panel.wallNow-panel.sample.wall_time>2 ? "Holding / restarting simulator — last sensor snapshot" :
                    "LIVE · "+panel.sample.family+" · flight "+panel.sample.episode
            }
            Text { text: "Yellow: planned route   Cyan: actual trail"; color: "#f2e659"; font.pixelSize: 12 }
            Text { text: "Magenta: next waypoint   Green: goal"; color: "#e4a2ed"; font.pixelSize: 12 }
            Text { visible: panel.sample.dynamic===true; text: "Violet: predicted obstacle motion (1.2 s)"; color: "#c69aff"; font.pixelSize: 12 }
            Row { spacing: 12;
                ViewCheck { text: "Route"; checked: true; palette.windowText: "white"; palette.text: "white"; onToggled: _EchoRescueCutaway.showRoute=checked }
                ViewCheck { text: "Trail"; checked: true; palette.windowText: "white"; palette.text: "white"; onToggled: _EchoRescueCutaway.showTrail=checked }
                ViewCheck { text: "LiDAR 3D"; checked: true; palette.windowText: "white"; palette.text: "white"; onToggled: _EchoRescueCutaway.showLidar=checked }
            }
            Row { spacing: 12;
                ViewCheck { text: "Map 3D"; checked: false; palette.windowText: "white"; palette.text: "white"; onToggled: _EchoRescueCutaway.showMap=checked }
                ViewCheck { text: "Prediction"; visible: panel.sample.dynamic===true; checked: true; onToggled: _EchoRescueCutaway.showMotion=checked }
                ViewCheck { text: "Waypoint"; checked: true; palette.windowText: "white"; palette.text: "white"; onToggled: _EchoRescueCutaway.showWaypoint=checked }
            }
            Text { text: "LiDAR — drone-centred range returns"; color: "#eaf4ff"; font.bold: true; font.pixelSize: 13 }
            Text { text: "Forward ↑ · orange below · cyan level · blue above"; color: "#9cb1c6"; font.pixelSize: 11 }
            Canvas {
                id: lidar; width: parent.width; height: 190
                onPaint: {
                    var c=getContext("2d"), w=width,h=height, cx=w/2,cy=h/2,scale=Math.min(w,h)/21;
                    c.fillStyle="#08111a";c.fillRect(0,0,w,h);c.lineWidth=1;c.strokeStyle="#294051";
                    for(var r=5;r<=10;r+=5){c.beginPath();c.arc(cx,cy,r*scale,0,Math.PI*2);c.stroke();c.fillStyle="#8098ab";c.fillText(r+"m",cx+r*scale-18,cy-4)}
                    c.beginPath();c.moveTo(cx,5);c.lineTo(cx,h-5);c.moveTo(5,cy);c.lineTo(w-5,cy);c.stroke();
                    var pts=panel.sample.lidar_body || [];
                    for(var i=0;i<pts.length;i++){
                        var p=pts[i];c.fillStyle=p[2]>.25?"#6ba8ff":p[2]<-.25?"#ffad59":"#54e9d6";
                        c.fillRect(cx-p[1]*scale-1.5,cy-p[0]*scale-1.5,3,3);
                    }
                    c.fillStyle="#ff762f";c.beginPath();c.moveTo(cx,cy-7);c.lineTo(cx-5,cy+5);c.lineTo(cx+5,cy+5);c.closePath();c.fill();
                }
            }
            Text { text: "Sensor-built map + route (top view)"; color: "#eaf4ff"; font.bold: true; font.pixelSize: 13 }
            Text { text: "Dark: unknown · pale: observed · red: occupied\nAmber: planning clearance · slice z="+(panel.sample.map_altitude || 0).toFixed(2)+" m"; color: "#9cb1c6"; font.pixelSize: 11 }
            Canvas {
                id: localMap; width: parent.width; height: 240
                onPaint: {
                    var c=getContext("2d"),w=width,h=height;
                    c.fillStyle="#08111a";c.fillRect(0,0,w,h);
                    var nx=panel.sample.map_width || 40,ny=panel.sample.map_height || 40,res=panel.sample.map_resolution || .25;
                    var unit=Math.min((w-20)/nx,(h-20)/ny),ox=(w-nx*unit)/2,oy=(h-ny*unit)/2;
                    var cells=panel.sample.map_cells || [],colors=["#17232f","#b1cbc4","#e5665d","#765a32"];
                    for(var x=0;x<nx;x++)for(var y=0;y<ny;y++){c.fillStyle=colors[cells[x*ny+y] || 0];c.fillRect(ox+x*unit,oy+(ny-1-y)*unit,unit+.3,unit+.3)}
                    function X(p){return ox+p[0]/res*unit} function Y(p){return oy+(ny-p[1]/res)*unit}
                    function line(points,color,width){if(!points.length)return;c.strokeStyle=color;c.lineWidth=width;c.beginPath();c.moveTo(X(points[0]),Y(points[0]));for(var i=1;i<points.length;i++)c.lineTo(X(points[i]),Y(points[i]));c.stroke()}
                    line(panel.sample.trail || [],"#2edbe8",2);line(panel.sample.route || [],"#fff05a",2.5);
                    function dot(p,color,r){if(!p)return;c.fillStyle=color;c.beginPath();c.arc(X(p),Y(p),r,0,Math.PI*2);c.fill()}
                    dot(panel.sample.goal,"#43e47b",5);dot(panel.sample.waypoint,"#fb72e6",5);dot(panel.sample.position,"#ff762f",5);
                    c.strokeStyle="#52687c";c.lineWidth=1;c.strokeRect(ox,oy,nx*unit,ny*unit);
                }
            }
            Text {
                width: parent.width; wrapMode: Text.WordWrap; color: "#b9cbdc"; font.pixelSize: 12
                text: "Replans: "+(panel.sample.replans || 0)+"  ·  Map updates: "+(panel.sample.map_updates || 0)+
                      "\nLive LiDAR hits: "+((panel.sample.lidar_body || []).length)+"  ·  Sensor age: "+((panel.sample.sensor_age_s || 0)*1000).toFixed(0)+" ms"
            }
            Text { width: parent.width; wrapMode: Text.WordWrap; text: "This is the actual LiDAR input and planner state, not a camera feed or a scripted route. Yellow plans can change as new space is observed."; color: "#839bb1"; font.pixelSize: 11 }
        }
    }
}
