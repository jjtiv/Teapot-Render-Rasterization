#include <iostream>
#include <fstream>
#include <strstream>
#include <math.h>
#include <cmath>
//#include <C:\Toolbox\Eigen3\Eigen\Dense>
#include <Eigen/Dense>
#define MAX std::numeric_limits<double>::max()

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


using namespace std;


bool EC = false;
double shadowBias = 1e-6;
Eigen::Matrix4d M, M_cam, M_per, M_vp;

double det(const Eigen::Vector3d &a, const Eigen::Vector3d &b, const Eigen::Vector3d &c) {
    return a[0]* (b[1] * c[2] - c[1] * b[2]) +
      b[0] * (c[1] * a[2] - a[1] * c[2]) +
      c[0] * (a[1] * b[2] - b[1] * a[2]);
}

struct Fill{
    Eigen::Vector3d rgb;
    double kd, ks, e, kt, ir;
};

class Surface{
    public:
        virtual void transformV() = 0;
        virtual Eigen::Vector3d getA() = 0;
        virtual Eigen::Vector3d getB() = 0;
        virtual Eigen::Vector3d getC() = 0;
        virtual Eigen::Vector3d getTA() = 0;
        virtual Eigen::Vector3d getTB() = 0;
        virtual Eigen::Vector3d getTC() = 0;

        virtual Eigen::Vector3d getN1() =0;
        virtual Eigen::Vector3d getN2() =0;
        virtual Eigen::Vector3d getN3() =0;
};

// class Triangle : public Surface{
//     public:
//         Eigen::Vector3d a,b,c;
//         Eigen::Vector3d ta, tb, tc;
//         Triangle(Eigen::Vector3d ai, Eigen::Vector3d bi, Eigen::Vector3d ci){
//             a = ai;
//             b = bi;
//             c = ci;
//         }
//         void setVal(Eigen::Vector3d& vec, Eigen::Vector4d mat){
//             vec[0] = mat[0];
//             vec[1] = mat[1];
//             vec[2] = mat[2];
//         }
//         void transformV() override {
//             Eigen::Vector4d TempA = {a[0], a[1], a[2], 1.0};
//             Eigen::Vector4d TempB = {b[0], b[1], b[2], 1.0};
//             Eigen::Vector4d TempC = {c[0], c[1], c[2], 1.0};

//             TempA = M_cam * TempA;
//             TempA = M_per * TempA;
//             if(TempA[3] != 0.0){
//                 TempA = TempA/TempA[3];
//             }
//             TempA = M_vp * TempA;

//             TempB = M_cam * TempB;
//             TempB = M_per * TempB;
//             if(TempB[3] != 0.0){
//                 TempB = TempB/TempB[3];
//             }
//             TempB = M_vp * TempB;

//             TempC = M_cam * TempC;
//             TempC = M_per * TempC;
//             if(TempC[3] != 0.0){
//                 TempC = TempC/TempC[3];
//             }
//             TempC = M_vp * TempC;



//             setVal(ta, TempA);
//             setVal(tb, TempB);
//             setVal(tc, TempC);
//         };
//         Eigen::Vector3d getA(){return a;}
//         Eigen::Vector3d getB(){return b;}
//         Eigen::Vector3d getC(){return c;}
//         Eigen::Vector3d getTA(){return ta;}
//         Eigen::Vector3d getTB(){return tb;}
//         Eigen::Vector3d getTC(){return tc;}
// };

class TrianglePatch : public Surface{
    public:
        Eigen::Vector3d a,b,c,n1,n2,n3;
        Eigen::Vector3d ta, tb, tc;
        TrianglePatch(Eigen::Vector3d ai, Eigen::Vector3d bi, Eigen::Vector3d ci, Eigen::Vector3d n1i, Eigen::Vector3d n2i, Eigen::Vector3d n3i){
            a = ai;
            b = bi;
            c = ci;
            n1 = n1i;
            n2 = n2i;
            n3 = n3i;
        }
        void setVal(Eigen::Vector3d& vec, Eigen::Vector4d mat){
            vec[0] = mat[0];
            vec[1] = mat[1];
            vec[2] = mat[2];
        }
        void transformV() override {
            Eigen::Vector4d TempA = {a[0], a[1], a[2], 1.0};
            Eigen::Vector4d TempB = {b[0], b[1], b[2], 1.0};
            Eigen::Vector4d TempC = {c[0], c[1], c[2], 1.0};

            TempA = M_cam * TempA;
            TempA = M_per * TempA;
            if(TempA[3] != 0.0){
                TempA = TempA/TempA[3];
            }
            TempA = M_vp * TempA;

            TempB = M_cam * TempB;
            TempB = M_per * TempB;
            if(TempB[3] != 0.0){
                TempB = TempB/TempB[3];
            }
            TempB = M_vp * TempB;

            TempC = M_cam * TempC;
            TempC = M_per * TempC;
            if(TempC[3] != 0.0){
                TempC = TempC/TempC[3];
            }
            TempC = M_vp * TempC;


            setVal(ta, TempA);
            setVal(tb, TempB);
            setVal(tc, TempC);
        };
        Eigen::Vector3d getA(){return a;}
        Eigen::Vector3d getB(){return b;}
        Eigen::Vector3d getC(){return c;}
        Eigen::Vector3d getTA(){return ta;}
        Eigen::Vector3d getTB(){return tb;}
        Eigen::Vector3d getTC(){return tc;}

        Eigen::Vector3d getN1(){return n1;}
        Eigen::Vector3d getN2(){return n2;}
        Eigen::Vector3d getN3(){return n3;}
};

struct Light{
    Eigen::Vector3d p, c;
};

struct Render{
    Eigen::Vector3d bcolor;
    Eigen::Vector3d from, at, up;
    double angle, hither;
    Eigen::Vector2d resolution;
    vector<Light> lights;
    vector<pair<Surface *, Fill> > surfaces;
    bool ec;
    Eigen::Matrix4d M;
    vector<pair<Surface *, Fill> > transSurf;

    Eigen::Vector3d* im;
    //double* depthBuffer;
};


void parseFile(Render& render, char* inputFile);
void vertexProcess();
void rasterize(Render& render, pair<Surface *, Fill> surfacePai, vector<double>& depthBuffer);
void blend();
void createImg();
void writeImg(Render& render, char* outputFile);
Eigen::Vector3d shade(Render& render, Fill fill, Eigen::Vector3d normal, Eigen::Vector3d viewDir, Eigen::Vector3d point);

Eigen::Vector3d shade(Render& render, Fill fill, Eigen::Vector3d normal, Eigen::Vector3d viewDir, Eigen::Vector3d point){
    Eigen::Vector3d ambientLight(0.0, 0.0, 0.0);

    Eigen::Vector3d color = ambientLight;
    
    for(const auto &light : render.lights){
        Eigen::Vector3d lightDir = (light.p - point).normalized(); 
        Eigen::Vector3d H = (viewDir + lightDir).normalized();

        double diffuse = max(0.0, normal.dot(lightDir));
        double specular = pow(max(0.0, normal.dot(H)), fill.e);

        double lightIntensity = 1.0 / sqrt(render.lights.size());

        color[0] += (fill.kd * fill.rgb[0] * diffuse + fill.ks * specular) * lightIntensity;
        color[1] += (fill.kd * fill.rgb[1] * diffuse + fill.ks * specular) * lightIntensity;
        color[2] += (fill.kd * fill.rgb[2] * diffuse + fill.ks * specular) * lightIntensity;
    }

    return color;
}

void writeImg(Render& render, char* outputFile){
    std::ofstream outfile(outputFile, std::ios::binary); // Open in binary mode
    if (outfile.is_open()) {
        outfile << "P6\n" << render.resolution[0] << " " << render.resolution[1] << "\n255\n";
        for (int i = 0; i < (render.resolution[0] * render.resolution[1]); i++) {


            int tempR = render.im[i][0] * 255;
            tempR = max(1, tempR);
            tempR = min(255, tempR);

            int tempG = render.im[i][1] * 255;
            tempG = max(1, tempG);
            tempG = min(255, tempG);

            int tempB = render.im[i][2] * 255;
            tempB = max(1, tempB);
            tempB = min(255, tempB);


            unsigned char r = static_cast<unsigned char>(tempR);
            unsigned char g = static_cast<unsigned char>(tempG);
            unsigned char b = static_cast<unsigned char>(tempB);
            
            // unsigned char r = static_cast<unsigned char>(min(tracer.im[i][0] * 255, 255.0));
            // unsigned char g = static_cast<unsigned char>(min(tracer.im[i][1] * 255, 255.0));
            // unsigned char b = static_cast<unsigned char>(min(tracer.im[i][2] * 255, 255.0));
            outfile.write(reinterpret_cast<char*>(&r), 1);
            outfile.write(reinterpret_cast<char*>(&g), 1);
            outfile.write(reinterpret_cast<char*>(&b), 1);
        }
    }
    outfile.close();
}




void rasterize(Render& render, pair<Surface *, Fill> surfacePair, vector<double>& depthBuffer){
    double minx = min(min(surfacePair.first->getTA().x(), surfacePair.first->getTB().x()), surfacePair.first->getTC().x());
    double miny = min(min(surfacePair.first->getTA().y(), surfacePair.first->getTB().y()), surfacePair.first->getTC().y());
    double maxx = max(max(surfacePair.first->getTA().x(), surfacePair.first->getTB().x()), surfacePair.first->getTC().x());
    double maxy = max(max(surfacePair.first->getTA().y(), surfacePair.first->getTB().y()), surfacePair.first->getTC().y());

    minx = max(0.0, minx);
    maxx = min(render.resolution[0] - 1, maxx);
    miny = max(0.0, miny);
    maxy = min(render.resolution[1] - 1, maxy);
    //Eigen::Vector3d normal = surfacePair.first->getN1().normalized();
    //Eigen::Vector3d point = surfacePair.first->getA();


    
    for(int y = miny; y <= maxy; y++){
        for(int x = minx; x <= maxx; x++){
            double lam1 = (x - surfacePair.first->getTB().x()) * (surfacePair.first->getTC().y() - surfacePair.first->getTB().y()) - (y - surfacePair.first->getTB().y()) * (surfacePair.first->getTC().x() - surfacePair.first->getTB().x());
            double lam2 = (x - surfacePair.first->getTC().x()) * (surfacePair.first->getTA().y() - surfacePair.first->getTC().y()) - (y - surfacePair.first->getTC().y()) * (surfacePair.first->getTA().x() - surfacePair.first->getTC().x());
            double lam3 = (x - surfacePair.first->getTA().x()) * (surfacePair.first->getTB().y() - surfacePair.first->getTA().y()) - (y - surfacePair.first->getTA().y()) * (surfacePair.first->getTB().x() - surfacePair.first->getTA().x());
            double area = (surfacePair.first->getTA().x() - surfacePair.first->getTB().x()) * (surfacePair.first->getTC().y() - surfacePair.first->getTB().y()) - (surfacePair.first->getTA().y() - surfacePair.first->getTB().y()) * (surfacePair.first->getTC().x() - surfacePair.first->getTB().x());

            lam1 = lam1 / area;
            lam2 = lam2 / area;
            lam3 = lam3 / area;

            if(lam1 >= 0 && lam2 >= 0 && lam3 >= 0){

                Eigen::Vector3d normal = lam1 * surfacePair.first->getN1() + lam2 * surfacePair.first->getN2() +  lam3 * surfacePair.first->getN3();
                normal.normalize();

                Eigen::Vector3d point = lam1 * surfacePair.first->getA() + lam2 * surfacePair.first->getB() + lam3 * surfacePair.first->getC();
               
                

                Eigen::Vector3d viewDir = (render.from - point).normalized();
                
                double z = lam1 * surfacePair.first->getTA().z() + lam2 * surfacePair.first->getTB().z() + lam3 * surfacePair.first->getTC().z();
                int pixelIndex = y * render.resolution[0] + x;

                //pass by ref?
                if(z < depthBuffer.at(pixelIndex)){ //z < depthBuffer.at(pixelIndex)
                    depthBuffer.at(pixelIndex) = z;
                    render.im[pixelIndex] = shade(render, surfacePair.second, normal, viewDir, point);
                }
            }
        }
    }
    

};

void vertexProcess(Render& render){
    for (unsigned int i = 0; i < render.surfaces.size(); i++) {
        const auto &surfacePair = render.surfaces[i];
        Surface *surface = surfacePair.first;
        surface->transformV();
    }
};

void parseFile(Render& render, char* inputFile){
    ifstream file(inputFile);
    if(!file.is_open()){
        cout << "Unable to open file." << endl;
        return;
    }


    string line;
    Fill currFill;
    string ch;
    while(getline(file, line)){
        switch(line[0]){
            case 'b':{
                stringstream ss(line);
                string junk;
                ss >> junk >> render.bcolor[0] >> render.bcolor[1] >> render.bcolor[2];
            
                break;
            }

            case 'v':{
                getline(file, line);
                string junk;
                stringstream fromss(line);
                fromss >> junk >> render.from[0] >> render.from[1] >> render.from[2];
      
                getline(file, line);
                stringstream atss(line);
                atss >> junk >> render.at[0] >> render.at[1] >> render.at[2];
        
                getline(file, line);
                stringstream upss(line);
                upss >> junk >> render.up[0] >> render.up[1] >> render.up[2];
        
                getline(file, line);
                stringstream angless(line);
                angless >> junk >> render.angle;
        
                getline(file, line);
                stringstream hitherss(line);
                hitherss >> junk >> render.hither;
        
                getline(file, line);
                stringstream resolutionss(line);
                resolutionss >> junk >> render.resolution[0] >> render.resolution[1];

                M_cam = Eigen::Matrix4d::Identity();
                Eigen::Vector3d forward = (render.at - render.from).normalized();
                Eigen::Vector3d right = render.up.cross(forward).normalized();
                Eigen::Vector3d upn = forward.cross(right).normalized();
                M_cam(0,0) = right[0]; M_cam(0,1) = right[1]; M_cam(0,2) = right[2]; M_cam(0,3) = -1 * right.dot(render.from);
                M_cam(1,0) = upn[0]; M_cam(1,1) = upn[1]; M_cam(1,2) = upn[2]; M_cam(1,3) = -1 * upn.dot(render.from);
                M_cam(2,0) = forward[0]; M_cam(2,1) = forward[1]; M_cam(2,2) = forward[2]; M_cam(2,3) = -1*forward.dot(render.from);
                M_cam(3,0) = 0.0; M_cam(3,1) = 0.0; M_cam(3,2) = 0.0; M_cam(3,3) = 1.0;

                M_per = Eigen::Matrix4d::Zero();
                double fov = render.angle * (M_PI/180.0);
                double aspect = render.resolution[0] / render.resolution[1];
                double nearPlane = render.hither;
                double farPlane = 1000.0;

                double tangentAngle = tan(fov/2.0);

                M_per(0,0) = 1.0 / (aspect * tangentAngle);
                M_per(1,1) = 1.0 / tangentAngle;
                M_per(2,2) = (farPlane + nearPlane) / (farPlane - nearPlane);
                M_per(2,3) = (2.0 * farPlane * nearPlane) / (farPlane - nearPlane);
                M_per(3,2) = -1.0;
                M_per(3,3) = 0.0;


                M_vp = Eigen::Matrix4d::Identity();
                double w = render.resolution[0];
                double h = render.resolution[1];

                M_vp(0,0) = w / 2.0;
                M_vp(1,1) = h / 2.0;
                M_vp(0,3) = w / 2.0;
                M_vp(1,3) = h / 2.0;
                M_vp(2,2) = (farPlane - nearPlane) / 2.0;
                M_vp(2,3) = (farPlane + nearPlane) / 2.0;
                M_vp(3,3) = 1.0;

                render.M = M_vp * M_per * M_cam;
                M = M_vp * M_per * M_cam;

                break;
            }

            case 'f':{
                stringstream ss(line);
                string junk;
                ss >> junk >> currFill.rgb[0] >> currFill.rgb[1] >> currFill.rgb[2] >> currFill.kd >> currFill.ks >> currFill.e >> currFill.kt >> currFill.ir;
                break;
            }

            case 'p': {
                bool patch = false;
                stringstream ssn(line);
                unsigned int nverts;
                
                if (line[1] == 'p') {
                    patch = true; 
                    //ssn >> ch; 
                }
                
                ssn >> ch >> nverts;
            
                vector<Eigen::Vector3d> vertices;
                vector<Eigen::Vector3d> normals;
                
                for (unsigned int i = 0; i < nverts; i++) {
                    getline(file, line);
                    stringstream ss(line);
                    Eigen::Vector3d v, n;
                    
                    if (patch) {
                        ss >> v[0] >> v[1] >> v[2] >> n[0] >> n[1] >> n[2];
                    } else {
                        ss >> v[0] >> v[1] >> v[2]; 
                    }
                    
                    vertices.push_back(v);
                    if (patch) {
                        n.normalize();  
                        normals.push_back(n);
                    }
                }
            
                // Handling the pp 3 case
                if (vertices.size() == 3) {
                    if (patch) {                        
                        render.surfaces.push_back(pair<Surface *, Fill>(
                            new TrianglePatch(vertices[0], vertices[1], vertices[2], 
                                              normals[0], normals[1], normals[2]), currFill));
                    }
                }
                
                // Handling the p 4 case
                else if (vertices.size() == 4) {
                    if (!patch) {
                        Eigen::Vector3d n0 = (vertices[1] - vertices[0]).cross(vertices[2] - vertices[0]);
                        Eigen::Vector3d n1 = (vertices[2] - vertices[1]).cross(vertices[3] - vertices[1]);
                        Eigen::Vector3d n2 = (vertices[3] - vertices[2]).cross(vertices[0] - vertices[2]);
                        Eigen::Vector3d n3 = (vertices[0] - vertices[3]).cross(vertices[1] - vertices[3]);
            
                        if (n0.dot(n1) > 0 && n0.dot(n2) > 0 && n0.dot(n3) > 0) {
                            render.surfaces.push_back(pair<Surface *, Fill>(
                                new TrianglePatch(vertices[0], vertices[1], vertices[2], n0, n1, n2), currFill));
                            render.surfaces.push_back(pair<Surface *, Fill>(
                                new TrianglePatch(vertices[0], vertices[2], vertices[3], n0, n2, n3), currFill));
                        }
                    }
                }
                
                break;
            }

            case 'l':{
                stringstream ss(line);
                Light l;
                string junk;
                ss >> junk >> l.p[0] >> l.p[1] >> l.p[2];
                if (!ss.eof()) {
                    ss>>l.c[0]>>l.c[1]>>l.c[2];
                    //coloredlights = true;
                }
                render.lights.push_back(l);
                break;
            }

            default:{
                break;
            }
        }
    }


    file.close();
    int inputSize = render.resolution[0] * render.resolution[1];
    render.im = new Eigen::Vector3d[inputSize];
    
}

void baseProj(char* inputFile, char* outputFile){
    Render render;
    parseFile(render, inputFile);
    vertexProcess(render);
    vector<double> depthBuffer(render.resolution[0] * render.resolution[1], numeric_limits<double>::infinity());


    for(int i = 0; i < render.resolution[0] * render.resolution[1]; i++){
        render.im[i] = render.bcolor;
        //depthBuffer[i] = std::numeric_limits<double>::infinity();
    }
    for(int i = 0; i < render.surfaces.size(); i++){
        const auto &surfacePair = render.surfaces[i];
        rasterize(render, surfacePair, depthBuffer);
    }

    // for(int i = 0; i < depthBuffer.size(); i++){
    //     if(depthBuffer.at(i) < 10000){
    //         cout << depthBuffer.at(i) << endl;
    //     }
    // }

    writeImg(render, outputFile);
};


int main(int argc, char* argv[]){

    baseProj(argv[1], argv[2]);
    cout << "Program finished." << endl;

    return 0;
}