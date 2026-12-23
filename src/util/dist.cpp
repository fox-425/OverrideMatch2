#include "util/dist.h"

Dist::Dist(int port):dist(port){}

double Dist::getIN() {return mmToIn*dist.get_distance();}
double Dist::getMM() {return dist.get_distance();}