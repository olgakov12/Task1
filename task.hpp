#include <vector>
#include <string>

using namespace std;

class Task{
public:
    virtual void read_filedata(const string &filename) = 0;
    virtual void solve() = 0;
    virtual void print() = 0;
    
};

class TSP: public Task{
private:
    struct Point{
        double x, y;
    };
    
    vector<Point> points;
    vector<vector<double>> dist_mat;
    vector<vector<int>> candidates;
    vector<int> curr_path;
    vector<int> pos;
    
    int num_cities;
    int num_candidates;
    
public:
    TSP(int k = 15);
    void read_filedata(const string &filename) override;
    void solve() override;
    void print() override;
private:
    void create_dist_mat();
    void create_candidates();
    double length() const;
    void create_main_path();
    void create_pos();
    void reverse_segment(int l, int r);
    bool twoopt_find_improve();
    bool threeopt_find_improve();
    void two_opt();
    void three_opt(int iters);

};
class Knapsack: public Task{
private:
    struct Item{
        int weight;
        int value;
    };
    
    vector<Item> items;
    vector<int> curr_solution;
    vector<int> best_solution;
    
    int num_items;
    int capacity;
    int best_value;
    int hamming_dist;
    
public:
    Knapsack(int dist = 1);
    void read_filedata(const string &filename) override;
    void solve() override;
    void print() override;
private:
    int solution_value(const vector<int>& solution);
    void create_main_solution();
    void generate_neighbours(const vector<int>& solution, int dist, vector<vector<int>>& neighbours);
    void improve_Hamming();
};
