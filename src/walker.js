class Walker {
    constructor(x, y, ppm, minShoulderCm, maxShoulderCm, minSpeedCmS, maxSpeedCmS) {
        this.position = createVector(x, y);
        this.velocity = createVector(0, 0);
        this.acceleration = createVector(0, 0);

        // Physical properties
        const minShoulderM = cmToMeters(minShoulderCm);
        const maxShoulderM = cmToMeters(maxShoulderCm);
        // Radius is half the shoulder width
        this.radius = (random(minShoulderM, maxShoulderM) * ppm) / 2;
        this.mass = 80; // kg (standard human)

        // Speed properties
        const minSpeed = cmpsToMps(minSpeedCmS);
        const maxSpeed = cmpsToMps(maxSpeedCmS);
        this.desiredSpeedMps = random(minSpeed, maxSpeed);
        this.maxSpeed = this.desiredSpeedMps * ppm;

        // Kinematic state
        this.currentHeading = 0;
        this.yieldTimer = 0;
        this.blockingPerson = null;

        // State
        this.id = nextPersonId();
        this.activity = null;
        this.color = color(random(230, 255), random(80, 120), random(50, 75));

        // Perception (compatible with Person interface)
        this.perceptionCone = new QtCone(x, y, 0, PI * 0.7, 4 * ppm);
        this.perceptionCircle = {
            x: x, y: y, r: 2 * ppm
        };
        this.currentlyPerceivedThings = {
            dynamic: [],
            targets: [],
            withinCircle: []
        };

        // Visuals
        this.major = this.radius * 2;
        this.minor = this.radius * 1.5;
    }

    // --- Interface for Activity/Move classes ---

    // Called by Activity to update perception geometry
    updatePerceptionCone(qt) {
        this.perceptionCone.x = this.position.x;
        this.perceptionCone.y = this.position.y;
        if (this.velocity.mag() > 0.1) {
            this.perceptionCone.angle = this.velocity.heading();
        }
        // The actual query is done by PeopleManager, this just updates the shape
    }

    update_heading(prev) {
        return this.velocity.heading();
    }

    // Called by Move to apply forces (We intercept this or use it as 'desired direction')
    applyForce(force) {
        // In SFM, external 'steering' is usually just the Driving Force.
        // If Move class sends us a force, we can treat it as an acceleration hint,
        // BUT for true SFM, we want to calculate forces ourselves based on a target.

        // However, to keep compatibility with 'Move' class which does path following:
        // The 'Move' class calculates a 'seek' force. We can infer the target direction from that.
        this.acceleration.add(force);
    }

    // --- Main Kinematic Loop ---

    update(dt) {
        if (this.yieldTimer > 0) {
            this.yieldTimer--;
            this.velocity.mult(0);
            return;
        }

        let target = null;
        if (this.activity && this.activity.currentMove && this.activity.state === 'MOVING') {
            target = this.activity.currentMove.targetWaypoint;
        }

        // If no target, stand still
        if (!target) {
            this.velocity.mult(0);
            return;
        }

        // Calculate direct path
        let desiredVector = p5.Vector.sub(target, this.position);
        let distToTarget = desiredVector.mag();

        // Arrived
        if (distToTarget < this.radius) {
            this.velocity.mult(0);
            return;
        }

        let baseAngle = desiredVector.heading();
        let chosenAngle = baseAngle;
        let lookAheadDist = this.radius * 3.0; // Probe ahead

        // Probing angles to find a clear path: 0, ±15°, ±30°, ±45°, ±60°, ±90°
        let anglesToProbe = [0, PI / 12, -PI / 12, PI / 6, -PI / 6, PI / 4, -PI / 4, PI / 3, -PI / 3, HALF_PI, -HALF_PI];

        let pathClear = false;
        this.blockingPerson = null; // Reset before probing

        for (let offset of anglesToProbe) {
            let testAngle = baseAngle + offset;
            if (this.checkClearance(testAngle, lookAheadDist)) {
                chosenAngle = testAngle;
                pathClear = true;
                break;
            }
        }

        // If completely blocked, determine if we should yield
        if (!pathClear) {
            if (this.blockingPerson) {
                let theyAreYielding = this.blockingPerson.yieldTimer > 0;
                let weShouldYield = this.id < this.blockingPerson.id;

                if (!theyAreYielding && weShouldYield) {
                    // Yield to them: pause for 0.5 to 1.5 seconds
                    this.yieldTimer = random(FPS * 0.5, FPS * 1.5);
                    this.velocity.mult(0);
                } else {
                    // We have right of way (or they are already yielding).
                    // Stand still this frame, hope a path opens up next frame.
                    this.velocity.mult(0);
                }
            } else {
                // Blocked by a static wall with no way around (e.g. stuck in a corner)
                this.velocity.mult(0.1); // Shuffle slightly
            }
        } else {
            // Direct kinematics: instant velocity
            this.velocity = p5.Vector.fromAngle(chosenAngle).mult(this.maxSpeed);
        }

        // Smoothly rotate the visual heading for aesthetics
        let angleDiff = chosenAngle - this.currentHeading;
        // normalize angleDiff to -PI .. PI
        angleDiff = Math.atan2(Math.sin(angleDiff), Math.cos(angleDiff));
        this.currentHeading += angleDiff * 0.2;

        this.position.add(p5.Vector.mult(this.velocity, dt));
    }

    checkClearance(angle, dist) {
        let dir = p5.Vector.fromAngle(angle);
        let nearby = this.currentlyPerceivedThings.dynamic || [];
        
        // Incremental raycast (Continuous Collision Detection)
        // Check points along the path rather than just the final destination
        for (let step = this.radius * 0.5; step <= dist; step += pixelsPerMeter * 0.2) {
            let probe = p5.Vector.add(this.position, p5.Vector.mult(dir, step));
            
            // 1. Static Obstacle Check
            if (spaceManager.isObstacle(probe.x, probe.y)) return false;
            
            // 2. Dynamic Obstacle Check (Other People)
            for (let other of nearby) {
                if (other === this) continue;
                
                // Strictly positional check! Where are they right now?
                let d = p5.Vector.dist(probe, other.position);
                
                // Personal space clearance
                let safeDistance = this.radius + (other.radius || other.major / 2) + (0.1 * pixelsPerMeter);
                if (d < safeDistance) {
                    this.blockingPerson = other; // Record who blocked us
                    return false;
                }
            }
        }
        return true;
    }

    // --- Visuals ---
    show() {
        push();
        translate(this.position.x, this.position.y);
        rotate(this.currentHeading);

        // Since we rotated, the positive X-axis is "forward".
        // A person's shoulders are wide side-to-side (Y-axis) and narrow front-to-back (X-axis).

        // Shoulders (Body)
        noStroke();
        fill(this.color);
        // Chest depth = this.radius, Shoulder width = this.radius * 2
        ellipse(0, 0, this.radius, this.radius * 2);

        // Head
        // Centered, slightly shifted forward
        fill(40, 240, 71);
        stroke(50, 100);
        strokeWeight(1);
        ellipse(this.radius * 0.15, 0, this.radius * 0.9, this.radius * 0.9);

        pop();
    }

    // Compatibility methods
    giveWay() { return createVector(0, 0); } // Handled by SFM
    returnToGoal(g) { return createVector(0, 0); } // Handled by SFM
}
