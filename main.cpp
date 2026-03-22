#include "task.hpp"
#include <iostream>

using namespace std;

int main(){
    Task* task = 0;
    
    string filename1 = "tsp_100_5";
    string filename2 = "ks_100_1";
    

    int type;
    cin >> type;

    if(type == 1) task = new TSP();
    else if(type == 2) task = new Knapsack();

    if(task){
        task->read_filedata(filename2);
        task->solve();
        task->print();

    }

    return 0;
}
