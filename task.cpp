#include "task.hpp"
#include <iostream>
#include <fstream>
#include <vector>
#include <cmath>
#include <algorithm>


TSP::TSP(int k){
    num_candidates = k;
}

void TSP::read_filedata(const string &filename){
    ifstream file(filename);
    if(!file.is_open()){
        cout << "Cannot open file: " + filename << endl;
    }
    
    file >> num_cities;
    int i;
    points.resize(num_cities);
    for(i = 0; i < num_cities; i++){
        file >> points[i].x >> points[i].y;
    }
    file.close();
}

void TSP::solve(){
    create_dist_mat();
    create_candidates();
    create_main_path();
    create_pos();

    two_opt();
    three_opt(2);
}

void TSP::print(){
    cout << "Tour length: " << length() << endl;

    int i;
    for(i = 0; i < num_cities; i++)
        cout << curr_path[i] << " ";
    cout << endl;
}


void TSP::create_dist_mat(){
    dist_mat.resize(num_cities);
    
    int i, j;
    for(i = 0; i < num_cities; i++){
        dist_mat[i].resize(num_cities, 0);
    }
    
    double dx, dy;
    for(i = 0; i < num_cities; i++){
        for(j = 0; j < num_cities; j++){
            dx = points[i].x - points[j].x;
            dy = points[i].y - points[j].y;
            dist_mat[i][j] = sqrt(dx * dx + dy * dy);
        }
    }
}

void TSP::create_candidates(){
    candidates.resize(num_cities);
    
    int i, j;
    for(i = 0; i < num_cities; i++){
        candidates[i].reserve(num_candidates);
        
        vector<pair<double,int>> tmp;
        tmp.reserve(num_cities - 1);
        
        for(j = 0; j < num_cities; j++){
            if(i == j) continue;
            tmp.emplace_back(dist_mat[i][j], j);
        }
        
        sort(tmp.begin(), tmp.end());
        
        for(j = 0; j < num_candidates && j < (int)tmp.size(); j++)
            candidates[i].push_back(tmp[j].second);
    }
}

void TSP::create_main_path(){
    vector<int> visited(num_cities, 0);
    curr_path.clear();
    curr_path.reserve(num_cities);
    
    int current = 0;
    curr_path.emplace_back(current);
    visited[current] = 1;
    
    int i, j;
    int best_city;
    double best_dist;
    for(i = 1; i < num_cities; i++){
        best_city = -1;
        best_dist = 1e12;
        
        for(j = 0; j < num_cities; j++){
            if(!visited[j]){
                double dist = dist_mat[current][j];
                if(dist < best_dist){
                    best_dist = dist;
                    best_city = j;
                }
            }
        }
        
        if(best_city == -1) break;
        
        current = best_city;
        visited[current] = 1;
        curr_path.emplace_back(current);
    }
}

void TSP::create_pos(){
    pos.resize(num_cities, 0);
    
    int i;
    for(i = 0; i < num_cities; i++){
        pos[curr_path[i]] = i;
    }
}

double TSP::length() const{
    double res = 0;
    
    int i;
    for(i = 0; i < num_cities - 1; i++){
        res += dist_mat[curr_path[i]][curr_path[i + 1]];
    }
    
    res += dist_mat[curr_path.back()][curr_path.front()];
    
    return res;
}

void TSP::reverse_segment(int l, int r){
    while(l < r){
        swap(curr_path[l], curr_path[r]);
        pos[curr_path[l]] = l;
        pos[curr_path[r]] = r;
        l++;
        r--;
    }
}

bool TSP::twoopt_find_improve(){
    int best_i = -1, best_j = -1;
    double best_improve = 0;
    
    int i, j, k;
    for(i = 0; i < num_cities; i++){
        int a = curr_path[i];
        int ni = (i + 1 == num_cities ? 0 : i + 1);
        int b = curr_path[ni];
        
        const auto& cand_list = candidates[a];
        
        for(k = 0; k < (int)cand_list.size(); k++){
            int c = cand_list[k];
            j = pos[c];
            
            if(i == j || ni == j) continue;
            
            int nj = (j + 1 == num_cities ? 0 : j + 1);
            if(nj == i) continue;
            
            int d = curr_path[nj];
            
            double old_dist = dist_mat[a][b] + dist_mat[c][d];
            double new_dist = dist_mat[a][c] + dist_mat[b][d];
            double improvement = old_dist - new_dist;
            
            if(improvement > best_improve){
                best_improve = improvement;
                best_i = i;
                best_j = j;
            }
        }
    }
    
    if(best_i != -1){
        if(best_i < best_j)
            reverse_segment(best_i + 1, best_j);
        else
            reverse_segment(best_j + 1, best_i);
        return true;
    }
    return false;
}

void TSP::two_opt(){
    while(twoopt_find_improve());
}


bool TSP::threeopt_find_improve(){
    int best_i = -1, best_j = -1, best_k = -1;
    int best_type = 0;
    double best_improve = 0;
    
    int i, j, k1, k2;
    for(i = 0; i < num_cities; i++){
        int A = curr_path[i];
        int i1 = (i + 1 == num_cities ? 0 : i + 1);
        int B = curr_path[i1];
        
        const auto& cand_list_A = candidates[A];
        
        for(k1 = 0; k1 < (int)cand_list_A.size(); k1++){
            int C = cand_list_A[k1];
            j = pos[C];
            
            if(i == j) continue;
            
            int j1 = (j + 1 == num_cities ? 0 : j + 1);
            int D = curr_path[j1];
            
            const auto& cand_list_C = candidates[C];
            
            for(k2 = 0; k2 < (int)cand_list_C.size(); k2++){
                int E = cand_list_C[k2];
                int k = pos[E];
                
                if(k == i || k == j) continue;
                
                int k1n = (k + 1 == num_cities ? 0 : k + 1);
                int F = curr_path[k1n];
                
                double d0 = dist_mat[A][B] + dist_mat[C][D] + dist_mat[E][F];
                
                double d1 = dist_mat[A][C] + dist_mat[B][D] + dist_mat[E][F];
                double d2 = dist_mat[A][B] + dist_mat[C][E] + dist_mat[D][F];
                double d3 = dist_mat[A][D] + dist_mat[E][B] + dist_mat[C][F];
                
                double improve1 = d0 - d1;
                double improve2 = d0 - d2;
                double improve3 = d0 - d3;
                
                if(improve1 > best_improve){
                    best_improve = improve1;
                    best_i = i;
                    best_j = j;
                    best_k = k;
                    best_type = 1;
                }
                
                if(improve2 > best_improve){
                    best_improve = improve2;
                    best_i = i;
                    best_j = j;
                    best_k = k;
                    best_type = 2;
                }
                
                if(improve3 > best_improve){
                    best_improve = improve3;
                    best_i = i;
                    best_j = j;
                    best_k = k;
                    best_type = 3;
                }
            }
        }
    }
    
    if(best_i != -1){
        if(best_type == 1){
            if(best_i < best_j)
                reverse_segment(best_i + 1, best_j);
            else
                reverse_segment(best_j + 1, best_i);
        }
        else if(best_type == 2){
            if(best_j < best_k)
                reverse_segment(best_j + 1, best_k);
            else
                reverse_segment(best_k + 1, best_j);
        }
        else if(best_type == 3){
            if(best_i < best_k)
                reverse_segment(best_i + 1, best_k);
            else
                reverse_segment(best_k + 1, best_i);
        }
        return true;
    }
    return false;
}

void TSP::three_opt(int iters){
    int i;
    for(i = 0; i < iters; i++){
        if(!threeopt_find_improve()) break;
    }
}




Knapsack::Knapsack(int dist): best_value(0), hamming_dist(dist){}
    
void Knapsack::read_filedata(const string &filename){
    ifstream file(filename);
    if(!file.is_open()){
        cout << "Cannot open file: " + filename << endl;
        return;
    }
    
    file >> num_items >> capacity;
    items.resize(num_items);
    int i;
    for(i = 0; i < num_items; i++){
        file >> items[i].value >> items[i].weight;
    }
    file.close();
}

void Knapsack::solve(){
    create_main_solution();
    improve_Hamming();
}

void Knapsack::print(){
    cout << "Best value: " << best_value << endl;
    
    int i;
    for(i = 0; i < num_items; i++) {
        cout << best_solution[i] << " ";
    }
    cout << endl;
}


int Knapsack::solution_value(const vector<int>& solution){
    int total_weight = 0;
    int total_value = 0;
    
    int i;
    for(i = 0; i < num_items; i++){
        if(solution[i]){
            total_weight += items[i].weight;
            total_value += items[i].value;
        }
    }
    
    return(total_weight <= capacity) ? total_value : -1;
}

void Knapsack::create_main_solution(){
    curr_solution.resize(num_items, 0);
    best_solution.resize(num_items, 0);
    best_value = 0;
}

void Knapsack::generate_neighbours(const vector<int>& solution, int dist, vector<vector<int>>& neighbours){
    if(dist == 0){
        neighbours.emplace_back(solution);
        return;
    }
    
    int i;
    vector<int> mask(num_items, 0);
    for(i = num_items - dist; i < num_items; i++){
        mask[i] = 1;
    }

    vector<int> neighbour;
    while(true){
        neighbour = solution;
        for(i = 0; i < num_items; i++){
            if(mask[i]){
                neighbour[i] ^= 1;
            }
        }
        neighbours.emplace_back(neighbour);
        
        if(!next_permutation(mask.begin(), mask.end())){
            break;
        }
    }
}

void Knapsack::improve_Hamming(){
    bool improved = true;
    
    while(improved){
        improved = false;
        
        vector<vector<int>> neighbours;
        generate_neighbours(curr_solution, hamming_dist, neighbours);
        
        for(auto& neighbour: neighbours){
            int value = solution_value(neighbour);
            if(value > best_value) {
                best_value = value;
                best_solution = neighbour;
                curr_solution = best_solution;
                improved = true;
                break;
            }
        }
    }
}


