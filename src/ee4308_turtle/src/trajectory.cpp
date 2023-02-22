#include "trajectory.hpp"
#include "common.hpp"

std::vector<Position> post_process(std::vector<Position> path, Grid &grid, bool checkLOS) // returns the turning points
{
    // (1) obtain turning points
    if (path.size() <= 2)
    { // path contains 0 to elements. Nothing to process
        return path;
    }

    // add path[0] (goal) to turning_points
    std::vector<Position> turning_points = {path.front()}; 
    // add intermediate turning points
    for (int n = 2; n < path.size(); ++n)
    {
        Position &pos_next = path[n];
        Position &pos_cur = path[n - 1];
        Position &pos_prev = path[n - 2];

        double Dx_next = pos_next.x - pos_cur.x;
        double Dy_next = pos_next.y - pos_cur.y;
        double Dx_prev = pos_cur.x - pos_prev.x;
        double Dy_prev = pos_cur.y - pos_prev.y;

        // use 2D cross product to check if there is a turn around pos_cur
        if (abs(Dx_next * Dy_prev - Dy_next * Dx_prev) > 1e-5)
        {   // cross product is small enough ==> straight
            turning_points.push_back(pos_cur);
        }
    }
    // add path[path.size()-1] (start) to turning_points
    turning_points.push_back(path.back());

    std::vector<Position> post_process_path;
    
    // (2) make it more any-angle
    // done by students
    if (checkLOS) {
        post_process_path.push_back(turning_points[0]);
        for (int i=1; i<turning_points.size()-1; i++) {
            if (!lineOfSight(post_process_path.back(), turning_points[i], grid)) {
                post_process_path.push_back(turning_points[i]);
            }
        }
        post_process_path.push_back(turning_points.back());
    } else {
        post_process_path = turning_points;
    }
    return post_process_path;
}

bool lineOfSight(Position curr, Position next, Grid &grid) {
    std::vector<Index> line = grid.los.get(grid.pos2idx(curr), grid.pos2idx(next));
    for (Index cell: line) {
        // if grid is occupied means not in line of sight
        if (!grid.get_cell(cell)) return false;
    }
    return true;
}

std::vector<Position> generate_trajectory_no_spline(Position pos_begin, Position pos_end, double average_speed, double target_dt, Grid & grid)
{
    // (1) estimate total duration
    double Dx = pos_end.x - pos_begin.x;
    double Dy = pos_end.y - pos_begin.y;
    double duration = sqrt(Dx*Dx + Dy*Dy) / average_speed;

    // (2) generate cubic / quintic trajectory
    // done by students
    
    //quantic trajectory starts
    double a0=0,a1=0,a2=0,a3=0,a4=0,a5=0;
    double b0=0,b1=0,b2=0,b3=0,b4=0,b5=0;
    double passing_speed=0.1,passing_acc=0; //speed and acceleration at start and end
    double vel_x=0,vel_y=0;
    double acc_x=0,acc_y=0;
    double length=dist_euc(pos_begin,pos_end);
     
    //x(t) =  a0 + a1t + a2t^2 + a3t^3 + a4t^4 + aa5t^5
    //vel(t) = 0 + a1 + 2a2t + 3a3T^2 + 4a4t^3 + 5a5t^4
    //acc(t) = 0 + 0 + 2a2 + 6a3T^ + 12a4t^2 + 20a5t^3
    
    vel_x=Dx*passing_speed / length;
    vel_y=Dy*passing_speed / length;   //similar triangle 
    acc_x=Dx*passing_acc / length;
    acc_y=Dy*passing_acc / length;   //acc = 0 as passing_acc set to 0 for simplicity
    
    a0=pos_begin.x;  //boundaries condition when t = 0
    b0=pos_begin.y;
    a1=vel_x;
    b1=vel_y;
    a2= 0.5 * acc_x;
    b2= 0.5 * acc_y;
    a3= (-10/pow(duration,3) * pos_begin.x) - (6/pow(duration,2) * vel_x) - (3/2/duration * acc_x) + (10/pow(duration,3) * pos_end.x) - (4/pow(duration,2) * vel_x) + (1/2/duration * acc_x);
    b3= (-10/pow(duration,3) * pos_begin.y) - (6/pow(duration,2) * vel_y) - (3/2/duration * acc_y) + (10/pow(duration,3) * pos_end.y) - (4/pow(duration,2) * vel_y) + (1/2/duration * acc_y);
    a4= (15/pow(duration,4) * pos_begin.x) + (8/pow(duration,3) * vel_x) + (3/2/pow(duration,2) * acc_x) + (-15/pow(duration,4) * pos_end.x) + (7/pow(duration,3) * vel_x) + (-1/pow(duration,2) * acc_x);
    b4= (15/pow(duration,4) * pos_begin.y) + (8/pow(duration,3) * vel_y) + (3/2/pow(duration,2) * acc_y) + (-15/pow(duration,4) * pos_end.y) + (7/pow(duration,3) * vel_y) + (-1/pow(duration,2) * acc_y);
    a5= (-6/pow(duration,5) * pos_begin.x) + (-3/pow(duration,4) * vel_x) + (-1/2/pow(duration,3) * acc_x) + (6/pow(duration,5) * pos_end.x) + (-3/pow(duration,4) * vel_x) + (1/2/pow(duration,3) * acc_x);
    b5= (-6/pow(duration,5) * pos_begin.y) + (-3/pow(duration,4) * vel_y) + (-1/2/pow(duration,3) * acc_y) + (6/pow(duration,5) * pos_end.y) + (-3/pow(duration,4) * vel_y) + (1/2/pow(duration,3) * acc_y);
    std::vector<Position> trajectory = {pos_begin};
    for (double time = target_dt; time < duration; time += target_dt)
    {
        trajectory.emplace_back(
            a0 + a1*time + a2*pow(time,2) + a3*pow(time,3)+a4*pow(time,4)+a5*pow(time,5),
            b0 + b1*time + b2*pow(time,2) + b3*pow(time,3)+b4*pow(time,4)+b5*pow(time,5)
        );
    } 
    //quantic trajectory ends

    // OR (2) generate targets for each target_dt
    //std::vector<Position> trajectory = {pos_begin};
    //for (double time = target_dt; time < duration; time += target_dt)
    //{
        //trajectory.emplace_back(
           // pos_begin.x + Dx*time / duration,
            //pos_begin.y + Dy*time / duration
        //);
    //}

    return trajectory; 
}

std::vector<Position> generate_trajectory_quintic(Position pos_begin, Position pos_end, double average_speed, double target_dt, Grid & grid)
{
    // (1) estimate total duration
    double Dx = pos_end.x - pos_begin.x;
    double Dy = pos_end.y - pos_begin.y;
    double duration = sqrt(Dx*Dx + Dy*Dy) / average_speed;

    // (2) generate cubic / quintic trajectory
    // done by students

    //quantic trajectory starts
    double a0=0,a1=0,a2=0,a3=0,a4=0,a5=0;
    double b0=0,b1=0,b2=0,b3=0,b4=0,b5=0;
    double passing_speed=0.1,passing_acc=0; //speed and acceleration at start and end
    double vel_x=0,vel_y=0;
    double acc_x=0,acc_y=0;
    double length=dist_euc(pos_begin,pos_end);

    //x(t) =  a0 + a1t + a2t^2 + a3t^3 + a4t^4 + aa5t^5
    //vel(t) = 0 + a1 + 2a2t + 3a3T^2 + 4a4t^3 + 5a5t^4
    //acc(t) = 0 + 0 + 2a2 + 6a3T^ + 12a4t^2 + 20a5t^3

    vel_x=Dx*passing_speed / length;
    vel_y=Dy*passing_speed / length;   //similar triangle 
    acc_x=Dx*passing_acc / length;
    acc_y=Dy*passing_acc / length;   //acc = 0 as passing_acc set to 0 for simplicity

    a0=pos_begin.x;  //boundaries condition when t = 0
    b0=pos_begin.y;
    a1=vel_x;
    b1=vel_y;
    //quintic trajectory
    a2= 0.5 * acc_x;
    b2= 0.5 * acc_y;
    a3= (-10/pow(duration,3) * pos_begin.x) - (6/pow(duration,2) * vel_x) - (3/2/duration * acc_x) + (10/pow(duration,3) * pos_end.x) - (4/pow(duration,2) * vel_x) + (1/2/duration * acc_x);
    b3= (-10/pow(duration,3) * pos_begin.y) - (6/pow(duration,2) * vel_y) - (3/2/duration * acc_y) + (10/pow(duration,3) * pos_end.y) - (4/pow(duration,2) * vel_y) + (1/2/duration * acc_y);
    a4= (15/pow(duration,4) * pos_begin.x) + (8/pow(duration,3) * vel_x) + (3/2/pow(duration,2) * acc_x) + (-15/pow(duration,4) * pos_end.x) + (7/pow(duration,3) * vel_x) + (-1/pow(duration,2) * acc_x);
    b4= (15/pow(duration,4) * pos_begin.y) + (8/pow(duration,3) * vel_y) + (3/2/pow(duration,2) * acc_y) + (-15/pow(duration,4) * pos_end.y) + (7/pow(duration,3) * vel_y) + (-1/pow(duration,2) * acc_y);
    a5= (-6/pow(duration,5) * pos_begin.x) + (-3/pow(duration,4) * vel_x) + (-1/2/pow(duration,3) * acc_x) + (6/pow(duration,5) * pos_end.x) + (-3/pow(duration,4) * vel_x) + (1/2/pow(duration,3) * acc_x);
    b5= (-6/pow(duration,5) * pos_begin.y) + (-3/pow(duration,4) * vel_y) + (-1/2/pow(duration,3) * acc_y) + (6/pow(duration,5) * pos_end.y) + (-3/pow(duration,4) * vel_y) + (1/2/pow(duration,3) * acc_y);
    std::vector<Position> trajectory = {pos_begin};

    for (double time = target_dt; time < duration; time += target_dt)
    {
        trajectory.emplace_back(
            a0 + a1*time + a2*pow(time,2) + a3*pow(time,3)+a4*pow(time,4)+a5*pow(time,5),
            b0 + b1*time + b2*pow(time,2) + b3*pow(time,3)+b4*pow(time,4)+b5*pow(time,5)
        );
    } 
    //quantic trajectory ends

    // OR (2) generate targets for each target_dt
    //std::vector<Position> trajectory = {pos_begin};
    //for (double time = target_dt; time < duration; time += target_dt)
    //{
        //trajectory.emplace_back(
           // pos_begin.x + Dx*time / duration,
            //pos_begin.y + Dy*time / duration
        //);
    //}

    return trajectory; 
}

std::vector<Position> generate_trajectory_cubic(Position pos_begin, Position pos_end, double average_speed, double target_dt, Grid & grid)
{
    // (1) estimate total duration
    double Dx = pos_end.x - pos_begin.x;
    double Dy = pos_end.y - pos_begin.y;
    double duration = sqrt(Dx*Dx + Dy*Dy) / average_speed;

    // (2) generate cubic / quintic trajectory
    // done by students

    //cubic trajectory starts
    double a0=0,a1=0,a2=0,a3=0;
    double b0=0,b1=0,b2=0,b3=0;
    double passing_speed=0.1,passing_acc=0; //speed and acceleration at start and end
    double vel_x=0,vel_y=0;
    double acc_x=0,acc_y=0;
    double length=dist_euc(pos_begin,pos_end);

    //x(t) =  a0 + a1t + a2t^2 + a3t^3 + a4t^4 + aa5t^5
    //vel(t) = 0 + a1 + 2a2t + 3a3T^2 + 4a4t^3 + 5a5t^4
    //acc(t) = 0 + 0 + 2a2 + 6a3T^ + 12a4t^2 + 20a5t^3

    vel_x=Dx*passing_speed / length;
    vel_y=Dy*passing_speed / length;   //similar triangle 
    acc_x=Dx*passing_acc / length;
    acc_y=Dy*passing_acc / length;   //acc = 0 as passing_acc set to 0 for simplicity

    a0=pos_begin.x;  //boundaries condition when t = 0
    b0=pos_begin.y;
    a1=vel_x;
    b1=vel_y;
    
    //cubic trajectory
    std::vector<Position> trajectory = {pos_begin};
    a2= (-3/pow(duration,2) * pos_begin.x) - (2/duration)*vel_x + (3/pow(duration,2) * pos_end.x) -1/duration * vel_x;
    a3= (2/pow(duration,3) * pos_begin.x) + (1/pow(duration, 2) * vel_x) - (2/pow(duration, 3) * pos_end.x) + (1/pow(duration,2)) * vel_x;
    b2= (-3/pow(duration,2) * pos_begin.y) - (2/duration)*vel_y + (3/pow(duration,2) * pos_end.y) -1/duration * vel_y;
    b3= (2/pow(duration,3) * pos_begin.y) + (1/pow(duration, 2) * vel_y) - (2/pow(duration, 3) * pos_end.y) + (1/pow(duration,2)) * vel_y;

    for (double time = target_dt; time < duration; time += target_dt)
    {
        trajectory.emplace_back(
            a0 + a1*time + a2*pow(time,2) + a3*pow(time,3),
            b0 + b1*time + b2*pow(time,2) + b3*pow(time,3)
        );
    } 
    //quantic trajectory ends

    // OR (2) generate targets for each target_dt
    //std::vector<Position> trajectory = {pos_begin};
    //for (double time = target_dt; time < duration; time += target_dt)
    //{
        //trajectory.emplace_back(
           // pos_begin.x + Dx*time / duration,
            //pos_begin.y + Dy*time / duration
        //);
    //}

    return trajectory; 
}

bool is_safe_trajectory(std::vector<Position> trajectory, Grid & grid)
{   // returns true if the entire path is accessible; false otherwise
    if (trajectory.size() == 0)
    {   // no path
        return false; 
    } 
    else if (trajectory.size() == 1)
    {   // goal == start
        return grid.get_cell(trajectory.front()); // depends on the only cell in the path
    }

    // if there are more than one turning points. Trajectory must be fine enough.
    for (int n=1; n<trajectory.size(); ++n)
    {
        if (!grid.get_cell(trajectory[n]))
            return false;
        /* // Use this if the trajectory points are not fine enough (distance > cell_size)
        Index idx_src = grid.pos2idx(trajectory[n-1]);
        Index idx_tgt = grid.pos2idx(trajectory[n]);
        
        grid.los.reset(idx_src, idx_tgt); // interpolate a straight line between points; can do away with los if points are fine enough.
        Index idx = idx_src;
        while (idx.i != idx_tgt.i || idx.j != idx_tgt.j)
        {
            if (!grid.get_cell(idx))
            {
                return false;
            }
            idx = grid.los.next();
        }
        */
    }
    return true;
}
