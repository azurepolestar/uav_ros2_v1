#include "trajectory_planning.h"

using namespace std;
using namespace ceres;

class F {
public: 

    F()
    {}
    
    template <typename T> bool operator()(const T* const p0, const T* const p1, const T* const p2, T* residual) const {

        T V0[3], V1[3];
        V0[0] = p1[0] - p0[0];
        V0[1] = p1[1] - p0[1];
        V0[2] = p1[2] - p0[2];

        V1[0] = p2[0] - p1[0];
        V1[1] = p2[1] - p1[1];
        V1[2] = p2[2] - p1[2];
        
        residual[0] = ceres::abs(pow(V1[0] - V0[0], 2) + pow(V1[1] - V0[1], 2) + pow(V1[2] - V0[2], 2) + T(1e-9));
        residual[1] = T(0.0);

        return true;
    }
};

int TrajectoryPlanning::replanningCheck(double current_time, int test_flag = 0)
{
    int replanning_flag;
    point ptwi(T_wi[0], T_wi[1], T_wi[2]);

    if (test_flag == 1 ||
        opt_path_points.size() == 0 || 
        min({ptwi - opt_path_points[1], ptwi - opt_path_points[2]}) > 0.5)
    {
        cout << "11" << endl;
        replanning_flag = 1;
        vector<double>().swap(knots);
        vector<point>().swap(opt_path_points);
        knots.push_back(current_time);
        knots.push_back(current_time);
        knots.push_back(current_time);
        knots.push_back(current_time);
    }
    else
    {
        cout << "21" << endl;
        replanning_flag = 0;
        int remove_index;
        for (int i = 0; i < knots.size(); i++)
        {
            if (knots[i] > current_time)
            {
                remove_index = i - 4;
                cout << "REMOVE_INDEX: " << remove_index << endl;
                cout << "CURRENT_TIME: " << current_time << endl;
                break;
            }
        }
        cout << "22" << endl; //bug here follow (MAY OVER SPEED)

        opt_path_points.erase(opt_path_points.begin(), opt_path_points.begin() + remove_index);
        knots.erase(knots.begin(), knots.begin() + remove_index);

        opt_path_points.erase(opt_path_points.begin() + 4, opt_path_points.end());
        knots.erase(knots.begin() + 6, knots.end());
    }
    cout << "3" << endl;

    /*cout << "---------------------------" << endl;
    cout << "knots: ";
    for (int i = 0; i < knots.size(); i++)
    {
        cout << std::fixed << knots[i] << " ";
    }
    cout << endl;
    for (int i = 0; i < opt_path_points.size(); i++)
    {
        opt_path_points[i].print();
    }
    cout << "---------------------------" << endl;*/
    cout << "REPLAN_FLAG: " << replanning_flag << endl;

    return replanning_flag;
}

double calculateFinalVelocity(double v0, double l, double a) {
    double t_max = (std::sqrt(v0 * v0 + 2 * a * l) - v0) / a;
    double v1_max = v0 + a * t_max;

    return v1_max;
}

void TrajectoryPlanning::bezierGeneration(int replanning_flag)
{
    double MAX_ACCELERATE = 0.5;
    double MAX_ANGLE_VEL = pi * 0.5;
    vector<double> exp_vs;
    vector<double> exp_ls;
    vector<double> exp_cs; ///////////////////////

    int start_index = replanning_flag == 1 ? 0 : 2;
    for (int i = start_index; i < local_opt_path_points.size(); i++)
    {
        opt_path_points.push_back(local_opt_path_points[i]);
    }

    if (replanning_flag == 0)
    {
        for (int i = 4; i < opt_path_points.size()-2; i++)
        {
            double l1 = opt_path_points[i-1] - opt_path_points[i];
            double l2 = opt_path_points[i] - opt_path_points[i+1];
            double d_angle = std::abs(pi - calculateAngle(opt_path_points[i-1], opt_path_points[i], opt_path_points[i+1]));
            double curvature = d_angle /*/ (l1 + l2) * 2.0*/;
            double length = (l1 + l2) / 2.0;
            exp_vs.push_back(min(length / (curvature / (MAX_ANGLE_VEL)), EXP_V));
            exp_ls.push_back(length);
            exp_cs.push_back(curvature); ///////////////////
        }

        exp_vs.insert(exp_vs.begin(), (opt_path_points[3] - opt_path_points[2])/(knots[5] - knots[4]));
        exp_ls.insert(exp_ls.begin(), opt_path_points[3] - opt_path_points[2]);
        exp_vs.push_back(0.0);
        exp_ls.push_back(0.3);
        exp_cs.insert(exp_cs.begin(), 0);///////////
        exp_cs.insert(exp_cs.end(), 0);////////////////

        for (int round = 0; round < int(EXP_V / MAX_ACCELERATE /0.3) + 1; round++)
        {
            for (int i = 1; i < exp_vs.size()-1; i++)
            {
                exp_vs[i] = min({exp_vs[i], calculateFinalVelocity(exp_vs[i-1], exp_ls[i-1], MAX_ACCELERATE),
                                             calculateFinalVelocity(exp_vs[i+1], exp_ls[i+1], MAX_ACCELERATE)});
                if (round == int(EXP_V / MAX_ACCELERATE /0.3))
                {
                    knots.push_back(knots.back() + exp_ls[i] / exp_vs[i]);
                }
            }
        }
        knots.push_back(knots.back() + exp_ls.back() / (exp_ls[exp_ls.size()-2] * 0.5 + 1e-9));
        knots.push_back(knots.back());
        knots.push_back(knots.back());
        knots.push_back(knots.back());
    }

    else
    {
        for (int i = 2; i < opt_path_points.size()-2; i++)
        {
            double l1 = opt_path_points[i-1] - opt_path_points[i];
            double l2 = opt_path_points[i] - opt_path_points[i+1];
            double d_angle = std::abs(pi - calculateAngle(opt_path_points[i-1], opt_path_points[i], opt_path_points[i+1]));
            double curvature = d_angle /*/ (l1 + l2 + 1e-9) * 2.0*/;
            double length = (l1 + l2) / 2.0;
            exp_vs.push_back(min(length / (curvature / (MAX_ANGLE_VEL) + 1e-9), EXP_V));
            exp_ls.push_back(length);
            exp_cs.push_back(curvature); ///////////////////
        }
        exp_vs.insert(exp_vs.begin(), 0.0);
        exp_ls.insert(exp_ls.begin(), 0.3);
        exp_vs.push_back(0.0);
        exp_ls.push_back(0.3);
        exp_cs.insert(exp_cs.begin(), 0);///////////
        exp_cs.insert(exp_cs.end(), 0);/////////////

        for (int round = 0; round < int(EXP_V / MAX_ACCELERATE /0.3) + 1; round++)
        {
            for (int i = 1; i < exp_vs.size()-1; i++)
            {
                exp_vs[i] = min({exp_vs[i], calculateFinalVelocity(exp_vs[i-1], exp_ls[i-1], MAX_ACCELERATE),
                                             calculateFinalVelocity(exp_vs[i+1], exp_ls[i+1], MAX_ACCELERATE)});
                if (round == int(EXP_V / MAX_ACCELERATE /0.3))
                {
                    knots.push_back(knots.back() + exp_ls[i] / exp_vs[i]);
                }
            }
        }
        knots.push_back(knots.back() + exp_ls.back() / (exp_ls[exp_ls.size()-2] * 0.5 + 1e-9));
        knots.push_back(knots.back());
        knots.push_back(knots.back());
        knots.push_back(knots.back());
    }

    cout << "---------------------------" << endl;
    cout << "knots: ";
    for (int i = 0; i < knots.size(); i++)
    {
        cout << std::fixed << knots[i] << " " << endl;
    }
    cout << endl;
    for (int i = 0; i < opt_path_points.size(); i++)
    {
        opt_path_points[i].print();
    }
    cout << "---------------------------" << endl;
    cout << "Control points: " << opt_path_points.size() << " " << "Knots: " << knots.size() << endl;
    cout << "---------------------------" << endl;
    for (int i = 0; i < exp_vs.size(); i++)
    {
        cout<< "v: " << exp_vs[i] << " c: " << exp_cs[i] << endl;
    }
    cout << "---------------------------" << endl;
}

void TrajectoryPlanning::vector2array() //the startNode in path planning should be the end node of the last point of the first b-spline 
{
    path_points_array_size = path_points.size()-3;
    for (int i = 1; i < path_points.size()-2; i++)
    {
        point p0 = path_points[i];
        point p1 = path_points[i+1];
        double dist = p1 - p0;
        int seg_num = int(dist / 0.3) + 1;
        double per_length = (p1 - p0)/seg_num;
        //cout << per_length << endl;
        
        if (i == 1)
        {
            path_points_each_size[i-1] = seg_num + 3;
            path_points_array[i-1][0][0] = path_points[0].x;
            path_points_array[i-1][0][1] = path_points[0].y;
            path_points_array[i-1][0][2] = path_points[0].z;
            for (int j = 0; j < seg_num + 1; j++)
            {
                path_points_array[i-1][j+1][0] = p0.x + (p1.x - p0.x)/seg_num * j;
                path_points_array[i-1][j+1][1] = p0.y + (p1.y - p0.y)/seg_num * j;
                path_points_array[i-1][j+1][2] = p0.z + (p1.z - p0.z)/seg_num * j;
                /*cout << path_points_array[i-1][j+1][0] << ", " 
                << path_points_array[i-1][j+1][1] << ", " << path_points_array[i-1][j+1][2] << endl;*/
            }
        }
        else
        {
            path_points_each_size[i-1] = seg_num + 2;
            for (int j = 0; j < seg_num + 1; j++)
            {
                path_points_array[i-1][j][0] = p0.x + (p1.x - p0.x)/seg_num * j;
                path_points_array[i-1][j][1] = p0.y + (p1.y - p0.y)/seg_num * j;
                path_points_array[i-1][j][2] = p0.z + (p1.z - p0.z)/seg_num * j;
                /*cout << path_points_array[i-1][j][0] << ", " 
                << path_points_array[i-1][j][1] << ", " << path_points_array[i-1][j][2] << endl;*/
            }
        }
        
        point after_point = path_points[i+1] + ((path_points[i+2] + (-path_points[i+1])).normalize() * per_length);
        path_points_array[i-1][path_points_each_size[i-1]-1][0] = after_point.x;
        path_points_array[i-1][path_points_each_size[i-1]-1][1] = after_point.y;
        path_points_array[i-1][path_points_each_size[i-1]-1][2] = after_point.z;
    }
}

void TrajectoryPlanning::array2vector() //Should be modified
{
    vector<point>().swap(local_opt_path_points);
    for (int i = 0; i < path_points_array_size; i++)
    {
        //cout << "----------------" << endl;
        for (int j = 0; j < path_points_each_size[i] - (i == path_points_array_size - 1 ? 0 : 2); j++)
        {
            local_opt_path_points.push_back(point(path_points_array[i][j][0], path_points_array[i][j][1], path_points_array[i][j][2]));
            //point(path_points_array[i][j][0], path_points_array[i][j][1], path_points_array[i][j][2]).print();
        }
    }   

}

void TrajectoryPlanning::adjustLength()
{
    for (int i = 0; i < path_points_array_size; i++)
    {
        double total_length = 0;
        for (int j = 0; j < path_points_each_size[i] - 1; j++) {
            total_length += (point(path_points_array[i][j]) - point(path_points_array[i][j+1]));
        }
        total_length /= path_points_each_size[i] - 1;
        point p_front = (point(path_points_array[i][0]) + (-point(path_points_array[i][1]))).normalize() * total_length 
                                + point(path_points_array[i][0]);
        point p_back = (point(path_points_array[i][path_points_each_size[i]-1]) 
                        + (-point(path_points_array[i][path_points_each_size[i]-2]))).normalize() * total_length 
                                + point(path_points_array[i][path_points_each_size[i]-1]);
    }
}

void TrajectoryPlanning::optimization()
{
    chrono::steady_clock::time_point t0 = chrono::steady_clock::now();
    vector2array();
    chrono::steady_clock::time_point t1 = chrono::steady_clock::now();
    chrono::duration<double> v2a_time_used = chrono::duration_cast<chrono::duration<double>>( t1-t0 );
    cout << "V2A = "<<v2a_time_used.count()<<" seconds. "<<endl;

    Problem problem;
    for (int i = 0; i < path_points_array_size; i++)
    {
        for (int j = 1; j < path_points_each_size[i]-1; j++)
        {
            if (point(path_points_array[i][j][0], path_points_array[i][j][1], path_points_array[i][j][2])
                     - point(T_wi[0], T_wi[1], T_wi[2]) > 4.0)
            {
                goto A;
            }
            problem.AddResidualBlock(
            new AutoDiffCostFunction<F, 2, 3, 3, 3>(
                new F()),
            NULL,//new CauchyLoss(0.5),
            path_points_array[i][j-1], path_points_array[i][j], path_points_array[i][j+1]);
        }
        problem.SetParameterBlockConstant(path_points_array[i][0]);
        problem.SetParameterBlockConstant(path_points_array[i][1]);
        problem.SetParameterBlockConstant(path_points_array[i][path_points_each_size[i]-2]);
        problem.SetParameterBlockConstant(path_points_array[i][path_points_each_size[i]-1]);
    }
    A:;

    Solver::Options options;
    options.max_num_iterations = 30;
    options.linear_solver_type = ceres::DENSE_QR;
    options.minimizer_progress_to_stdout = true;
    options.initial_trust_region_radius = 0.005;
    options.max_trust_region_radius = 0.05;
    options.trust_region_strategy_type = DOGLEG;
    //options.dogleg_type = SUBSPACE_DOGLEG;
    //options.minimizer_type = LINE_SEARCH;
    Solver::Summary summary;
    /*for (int i = 0; i < 10; i++)
    {
        adjustLength();
        ceres::Solve ( options, &problem, &summary );
    }*/
    ceres::Solve ( options, &problem, &summary );
    std::cout << summary.BriefReport() << "\n";

    chrono::steady_clock::time_point t2 = chrono::steady_clock::now();
    chrono::duration<double> opt_time_used = chrono::duration_cast<chrono::duration<double>>( t2-t1 );
    cout << "OPT = "<<opt_time_used.count()<<" seconds. "<<endl;

    array2vector();

    chrono::steady_clock::time_point t3 = chrono::steady_clock::now();
    chrono::duration<double> a2v_time_used = chrono::duration_cast<chrono::duration<double>>( t3-t2 );
    cout << "A2V = "<<a2v_time_used.count()<<" seconds. "<<endl;
}