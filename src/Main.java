import javax.swing.*;
import javax.swing.Timer;
import java.awt.*;
import java.io.*;
import java.nio.file.Files;
import java.util.*;
import java.util.List;

public class Main {

    // Note: This MCL assumes that heading has no error

    static final String INPUT_PATH = "example.csv";

    static final double FIELD_W = 144.0; // field width
    static final double FIELD_H = 144.0; // field height

    static final int NUM_PARTICLES = 300; // number of particles
    static final double SENSOR_SIGMA = 1.5; // how much error sensors are assumed to have
    static final double MAX_DIST = 60.0; // max distance the distance sensors can read

    static final double MOVE_NOISE = 0.05 * Math.sqrt(10); // noise associated with move step
    //static final double ANG_NOISE = 0.02; // not used because heading is assumed to be error free
    static final double LAT_NOISE = 0.3 * Math.sqrt(10); // noise associated with lateral movement
    static final double RESAMPLE_NOISE = 0.5; // noise associated with resampling step

    static final int CANVAS_W = 700;
    static final double SCALE = CANVAS_W / FIELD_W;

    // accumulated movement between distance sensor updates
    static double accDx = 0;
    static double accDy = 0;

    static Timer timer;
    static int subStep = 0;   // 0..10 inside one sensor frame, with 10 being distance sensor update

    static class Pose {
        double x, y, heading, weight, logW;
        Pose(double x, double y, double h) {
            this.x = x; this.y = y; this.heading = h; this.weight = 1.0; this.logW = 0.0;
        }
        Pose(double x, double y) {
            this.x = x; this.y = y; this.heading = 0.0; this.weight = 1.0; this.logW = 0.0;
        }
    }

    static class Circle {
        double x,y,r;
        Circle(double x,double y,double r){this.x=x;this.y=y;this.r=r;}
    }

    static class Segment {
        double x1,y1,x2,y2;
        Segment(double a,double b,double c,double d){x1=a;y1=b;x2=c;y2=d;}
    }

    static class Sensor {
        double dx, dy, angle;
        Sensor(double dx,double dy,double a){this.dx=dx;this.dy=dy;this.angle=a;}
    }

    static class OdomLine {
        double axial, headingDeg;
        OdomLine(double a,double h){axial=a;headingDeg=h;}
    }

    static class SensorLine {
        double[] d = new double[3];
    }


    static List<OdomLine> odom = new ArrayList<>();
    static List<SensorLine> sensorsIn = new ArrayList<>();
    static List<Long> timestamps = new ArrayList<>();

    static List<Pose> particles = new ArrayList<>();
    static Pose deadReckoning;

    static List<Circle> circles = new ArrayList<>();
    static List<Segment> segments = new ArrayList<>();
    static List<Sensor> sensors = new ArrayList<>();

    static Random rng = new Random(0);

    static int step = 0;


    public static void main(String[] args) throws Exception {
        loadInput(INPUT_PATH);
        initMap();
        initSensors();
        initParticles(59, 24.5, Math.toRadians(90));

        SwingUtilities.invokeLater(Main::startUI);
    }


    static void loadInput(String path) throws Exception {
        List<String> lines = Files.readAllLines(new File(path).toPath());
        lines.removeFirst(); // skip header
        for (String line : lines) {
            String[] p = line.trim().split(",");
            timestamps.add(Long.parseLong(p[0].trim())); // first column = timestamp

            /* formatted like this because odom sensors are read
             10x as often as distance sensors: ~10ms vs ~100ms*/

            // 10 odometry updates
            for (int j = 0; j < 10; j++) {
                double axial = Double.parseDouble(p[1 + j*2].trim());
                double heading = Double.parseDouble(p[1 + j*2 + 1].trim());
                odom.add(new OdomLine(axial, heading));
            }

            // sensor update (last 3 columns)
            SensorLine sl = new SensorLine();
            sl.d[0] = Double.parseDouble(p[p.length - 3].trim());
            sl.d[1] = Double.parseDouble(p[p.length - 2].trim());
            sl.d[2] = Double.parseDouble(p[p.length - 1].trim());
            sensorsIn.add(sl);
        }
    }


    static void initParticles(double x,double y,double h){
        particles.clear();
        for(int i=0;i<NUM_PARTICLES;i++){
            particles.add(new Pose(
                    x + rng.nextGaussian()*0.2,
                    y + rng.nextGaussian()*0.2,
                    h
            ));
        }
        deadReckoning = new Pose(x,y,h);
    }

    static void initSensors(){
        // initializing distance sensors with proper offsets
        sensors.add(new Sensor(2, 6.375, Math.toRadians(90)));   // left
        sensors.add(new Sensor(-5, 0.3, Math.toRadians(180)));   // back
        sensors.add(new Sensor(2,-6.375, Math.toRadians(-90)));  // right
    }

    static void initMap(){
        // map of field for VEX Push Back
        segments.add(new Segment(0.5,0.5,143.5,0.5));
        segments.add(new Segment(143.5,0.5,143.5,143.5));
        segments.add(new Segment(143.5,143.5,0.5,143.5));
        segments.add(new Segment(0.5,143.5,0.5,0.5));

        segments.add(new Segment(26.828,48,24,50.828));
        segments.add(new Segment(24,50.828,21.172,48));
        segments.add(new Segment(26.828,96,24,93.172));
        segments.add(new Segment(24,93.172,21.172,96));
        segments.add(new Segment(117.172,48,120,50.828));
        segments.add(new Segment(120,50.828,122.828,48));
        segments.add(new Segment(117.172,96,120,93.172));
        segments.add(new Segment(120,93.172,122.828,96));
        segments.add(new Segment(71.646,69.172,69.172,71.646));
        segments.add(new Segment(74.828,72.354,72.354,74.828));



        circles.add(new Circle(24,3,2.5));
        circles.add(new Circle(24,141,2.5));
        circles.add(new Circle(120,3,2.5));
        circles.add(new Circle(120,141,2.5));
    }

    static void printSpread() {
        // printing variance of particles; debugging function
        double meanX = 0, meanY = 0;
        int n = particles.size();

        for (Pose p : particles) {
            meanX += p.x;
            meanY += p.y;
        }
        meanX /= n;
        meanY /= n;

        double varX = 0, varY = 0;
        for (Pose p : particles) {
            double dx = p.x - meanX;
            double dy = p.y - meanY;
            varX += dx * dx * p.weight;
            varY += dy * dy * p.weight;
        }

        System.out.printf(
                "%.3f, %.3f\n",
                varX, varY
        );
    }

    static Pose estimatePose() {
        // estimate actual position of robot
        double sx = 0, sy = 0, sw = 0;
        for (Pose p : particles) {
            sx += p.x * p.weight;
            sy += p.y * p.weight;
            sw += p.weight;
        }
        return new Pose(sx / sw, sy / sw, deadReckoning.heading);
    }

    static double getVarX(Pose est) {
        double v = 0;
        for (Pose p : particles) {
            double dx = p.x - est.x;
            v += p.weight * dx * dx;
        }
        return v;
    }

    static double getVarY(Pose est) {
        double v = 0;
        for (Pose p : particles) {
            double dy = p.y - est.y;
            v += p.weight * dy * dy;
        }
        return v;
    }

    static void stepOnce(JPanel p) {
        // step through the data
        if (subStep < 10) {
            OdomLine o = odom.get(step * 10 + subStep);
            applyMotion(o);
        } else {
            SensorLine sl = sensorsIn.get(step);
            stepMCL(sl);
            step++;
        }
        subStep = (subStep + 1) % 11;
    }


    static double lastAxial = Double.NaN;
    static double lastHeading = Double.NaN;

    static void applyMotion(OdomLine o) {
        // apply motion from odometry sensors
        if(Double.isNaN(lastAxial)){
            lastAxial = o.axial;
            lastHeading = o.headingDeg;
            return;
        }

        double dA = o.axial - lastAxial;
        double dH = Math.toRadians(o.headingDeg - lastHeading);
        double mid = Math.toRadians((o.headingDeg + lastHeading) * 0.5);

        double localX = 0;
        double localY = (Math.abs(dH)<1e-6) ? dA :
                2*Math.sin(dH/2)*(dA/dH);

        double dx = localY*Math.cos(mid) - localX*Math.sin(mid);
        double dy = localY*Math.sin(mid) + localX*Math.cos(mid);

        accDx += dx;
        accDy += dy;

        deadReckoning.x += dx;
        deadReckoning.y += dy;
        deadReckoning.heading = Math.toRadians(o.headingDeg);

        lastAxial = o.axial;
        lastHeading = o.headingDeg;
    }


    static void stepMCL(SensorLine sl) {
        int N = particles.size();

        double latDx = -accDy;
        double latDy = accDx;

        // add movement noise
        for(Pose p : particles) {
            double scale = 1.0 + rng.nextGaussian(0.0, MOVE_NOISE);
            double latNoise = rng.nextGaussian(0.0, LAT_NOISE);
            p.x += scale * accDx + latDx * latNoise;
            p.y += scale * accDy + latDy * latNoise;
        }

        accDx = 0;
        accDy = 0;

        for(Pose p : particles) {
            p.logW = 0.0;
        }

        double mult = 1.0/(2*SENSOR_SIGMA*SENSOR_SIGMA);
        double heading = deadReckoning.heading;

        // calculate log weights based on how well sensor readings match expected readings
        for(int s=0;s<3;s++) {
            Sensor se = sensors.get(s);
            double measured = Math.min(sl.d[s], MAX_DIST);

            double dx = Math.cos(heading + se.angle);
            double dy = Math.sin(heading + se.angle);

            double sdx = se.dx*Math.cos(heading) - se.dy*Math.sin(heading);
            double sdy = se.dx*Math.sin(heading) + se.dy*Math.cos(heading);

            for(int i=0;i<N;i++) {
                Pose p = particles.get(i);
                double exp = expected(p, sdx, sdy, dx, dy);
                double err = Math.min(exp,MAX_DIST) - measured;
                p.logW -= err * err * mult;
            }
        }

        double maxLogW = -Double.MAX_VALUE;
        for (Pose p : particles) {
            maxLogW = Math.max(maxLogW, p.logW);
        }

        // update and normalize particle weights
        double sum = 0;
        for (Pose p : particles) {
            p.weight = Math.exp((p.logW - maxLogW) / sensors.size());
            sum += p.weight;
        }
        if (sum <= 0) {
            for (Pose p : particles) p.weight = 1.0 / particles.size();
        } else {
            for (Pose p : particles) p.weight /= sum;
        }

        // get MCL pose estimation
        Pose est = estimatePose();
        double varX = getVarX(est);
        double varY = getVarY(est);

        // how much do we trust the dead reckoning vs MCL?
        double good = 1.25, bad = 2.5; // 1.75, 3.25

        double trustX = varX <= good ? 1.0 : varX >= bad ? 0.0 : (bad - varX) / (bad - good);
        double trustY = varY <= good ? 1.0 : varY >= bad ? 0.0 : (bad - varY) / (bad - good);

        double baseAlpha = 0.3;
        deadReckoning.x += baseAlpha * trustX * (est.x - deadReckoning.x);
        deadReckoning.y += baseAlpha * trustY * (est.y - deadReckoning.y);



        //printSpread();
        resample();
    }


    static double expected(Pose p,double sdx,double sdy,double dx,double dy) {
        // raycast of distance sensor to get expected reading
        double ox=p.x+sdx, oy=p.y+sdy;
        double best=MAX_DIST;
        for(Circle c:circles) {
            double t=rayCircle(ox,oy,dx,dy,c,best);
            if(t!=-1) best=Math.min(best,t);
        }
        for(Segment s:segments) {
            double t=raySegment(ox,oy,dx,dy,s);
            if(t!=-1) best=Math.min(best,t);
        }
        return best;
    }

    static double rayCircle(double ox, double oy, double dx, double dy, Circle c, double maxDist) {
        // return distance for ray to hit circle and -1 otherwise
        double fx = c.x - ox;
        double fy = c.y - oy;

        double tProj = fx * dx + fy * dy;

        double dPerp2 = fx * fx + fy * fy - tProj * tProj;

        // early exit if circle cannot be hit
        if (tProj + c.r < 0 || tProj - c.r > maxDist || dPerp2 > c.r * c.r) return -1.0;

        double b = -2.0 * tProj;  // same as 2 * (-fx*dx - fy*dy)
        double cc = fx * fx + fy * fy - c.r * c.r;

        double discriminant = b * b - 4.0 * cc;
        if (discriminant < 0.0) return -1.0;

        double sqrtD = Math.sqrt(discriminant);
        double t1 = (-b - sqrtD) * 0.5;
        if (t1 >= 0.0 && t1 <= maxDist) return t1;

        double t2 = (-b + sqrtD) * 0.5;
        return (t2 >= 0.0 && t2 <= maxDist) ? t2 : -1.0;
    }


    static double raySegment(double ox, double oy, double dx, double dy, Segment s) {
        // return distance for ray to hit segment and -1 otherwise
        double rx = s.x2 - s.x1;
        double ry = s.y2 - s.y1;

        double det = -dx * ry + dy * rx;
        if (Math.abs(det) < 1e-9) return -1.0;

        double cx = s.x1 - ox;
        double cy = s.y1 - oy;

        double t = (cx * (-ry) - cy * (-rx)) / det;
        double u = (dx * cy - dy * cx) / det;

        return (t >= 0 && u >= 0 && u <= 1) ? t : -1.0;
    }


    static void resample() {
        // resample particles based on particle weight
        Pose est = estimatePose();
        double spread = 0.0;
        for (Pose p : particles) {
            double dx = p.x - est.x;
            double dy = p.y - est.y;
            spread += dx*dx + dy*dy;
        }
        spread = Math.sqrt(spread / particles.size());
        double mult = Math.min(1.0, Math.max(spread, 0.25));

        List<Pose> next=new ArrayList<>();
        double[] cdf=new double[particles.size()];
        cdf[0]=particles.get(0).weight;
        for(int i=1;i<cdf.length;i++) cdf[i]=cdf[i-1]+particles.get(i).weight;

        double step=1.0/particles.size();
        double r=rng.nextDouble()*step;
        int i=0;

        for(int m=0;m<particles.size();m++) {
            double u=r+m*step;
            while(u>cdf[i]) i++;
            Pose b=particles.get(i);

            next.add(new Pose(
                    b.x+rng.nextGaussian()*RESAMPLE_NOISE * mult,
                    b.y+rng.nextGaussian()*RESAMPLE_NOISE * mult
            ));
        }
        particles=next;
    }


    static int computeDelayMs() {
        if (step + 1 >= timestamps.size()) return 10;

        long dt = timestamps.get(step + 1) - timestamps.get(step);
        dt = Math.max(dt, 1); // safety
        return (int)Math.max(1, dt / 11);
    }

    static void startUI() {
        JFrame f=new JFrame("MCL Visualizer");
        JPanel p=new JPanel() {
            protected void paintComponent(Graphics g0) {
                super.paintComponent(g0);
                Graphics2D g=(Graphics2D)g0;

                // Background
                g.setColor(Color.WHITE);
                g.fillRect(0,0,CANVAS_W,(int)(FIELD_H*SCALE));

                // Draw walls
                g.setColor(Color.BLACK);
                for(Segment s:segments) {
                    int x1=(int)(s.x1*SCALE), y1=(int)((FIELD_H-s.y1)*SCALE);
                    int x2=(int)(s.x2*SCALE), y2=(int)((FIELD_H-s.y2)*SCALE);
                    g.drawLine(x1,y1,x2,y2);
                }

                // Draw obstacles
                for(Circle c:circles) {
                    int x=(int)((c.x-c.r)*SCALE), y=(int)((FIELD_H-(c.y+c.r))*SCALE);
                    int d=(int)(c.r*2*SCALE);
                    g.drawOval(x,y,d,d);
                }

                // Draw particles
                g.setColor(Color.BLUE);
                for(Pose po:particles) {
                    int x=(int)(po.x*SCALE);
                    int y=(int)((FIELD_H-po.y)*SCALE);
                    g.fillOval(x-1,y-1,2,2);
                }

                // Draw estimated pose
                Pose est=deadReckoning;
                g.setColor(Color.MAGENTA);
                g.fillOval((int)(est.x*SCALE)-4,(int)((FIELD_H-est.y)*SCALE)-4,8,8);


            }
        };

        f.add(p);
        f.setSize(CANVAS_W+16,(int)(FIELD_H*SCALE)+39);
        f.setVisible(true);

        /*timer = new Timer(1, null);

        timer.addActionListener(e -> {
            if (step >= sensorsIn.size()) {
                timer.stop();
                return;
            }

            stepOnce(p);
            p.repaint();

            // when a sensor step just finished, update delay
            if (subStep == 0) {
                timer.setDelay(computeDelayMs());
            }
        });

        timer.setDelay(computeDelayMs());
        timer.start();*/


        /*double time = System.currentTimeMillis();
        while(step<sensorsIn.size()) {
            stepOnce(p);
        }
        System.out.println("done: " + (System.currentTimeMillis() - time));*/

        new Timer(0, e->{
            if(step<sensorsIn.size()) {
                stepOnce(p);
                p.repaint();
            }
        }).start();
    }
}