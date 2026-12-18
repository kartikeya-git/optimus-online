// Rigid mesh broad phase and triangle separating-axis clearance screen.
// A separating projection larger than margin is sufficient for clearance.
// A positive hit is conservative and needs examination, never silent filtering.
#include <vector>
#include <cmath>
#include <algorithm>
using namespace std;
struct V {
    double x[3];
    double& operator[](int i){return x[i];}
    double operator[](int i)const{return x[i];}
    V operator-(V b)const{return {x[0]-b[0],x[1]-b[1],x[2]-b[2]};}
};
static double dot(V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static V cross(V a,V b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
struct Box {
    V lo,hi;
    void grow(const Box& b){for(int i=0;i<3;i++){lo[i]=min(lo[i],b.lo[i]);hi[i]=max(hi[i],b.hi[i]);}}
    bool clear(const Box& b,double e)const{
        for(int i=0;i<3;i++)if(hi[i]+e<b.lo[i] || b.hi[i]+e<lo[i])return true;
        return false;
    }
};
struct Tri {
    V p[3],edge[3],normal;
    Box box;
    int id;
    void prep() {
        box={p[0],p[0]};
        for(int i=0;i<3;i++){edge[i]=p[(i+1)%3]-p[i];box.grow({p[i],p[i]});}
        normal=cross(edge[0],edge[1]);
    }
    bool close(const Tri& b,double e)const{
        if(box.clear(b.box,e))return false;
        auto sep=[&](V axis){
            double d=dot(axis,axis);
            if(d<1e-20)return false;
            double l=dot(p[0],axis),h=l,u=dot(b.p[0],axis),v=u;
            for(int i=1;i<3;i++){
                double a=dot(p[i],axis),c=dot(b.p[i],axis);
                l=min(l,a);h=max(h,a);u=min(u,c);v=max(v,c);
            }
            double gap=max(l-v,u-h);
            return gap>0 && gap*gap>e*e*d;
        };
        if(sep(normal)||sep(b.normal))return false;
        for(int i=0;i<3;i++){
            if(sep(cross(normal,edge[i]))||sep(cross(b.normal,b.edge[i])))return false;
            for(int j=0;j<3;j++)if(sep(cross(edge[i],b.edge[j])))return false;
        }
        return true;
    }
};
struct Node { Box box; int lo,hi,left=-1,right=-1; };
struct Mesh{
    vector<Tri> tri;
    vector<Node> nodes;
    int build(int l,int h){
        int i=nodes.size();nodes.push_back({tri[l].box,l,h});
        for(int j=l+1;j<h;j++)nodes[i].box.grow(tri[j].box);
        if(h-l>4){
            V span=nodes[i].box.hi-nodes[i].box.lo;
            int ax=max_element(span.x,span.x+3)-span.x;
            int mid=(l+h)/2;
            nth_element(tri.begin()+l,tri.begin()+mid,tri.begin()+h,[&](const Tri&a,const Tri&b){
                return a.box.lo[ax]+a.box.hi[ax]<b.box.lo[ax]+b.box.hi[ax];});
            int a=build(l,mid),b=build(mid,h);
            nodes[i].left=a;nodes[i].right=b;
        }
        return i;
    }
    bool near(const Mesh&b,double e,int i,int j,int*result)const{
        const auto&x=nodes[i];const auto&y=b.nodes[j];
        if(x.box.clear(y.box,e))return false;
        if(x.left<0 && y.left<0){
            for(int k=x.lo;k<x.hi;k++)for(int m=y.lo;m<y.hi;m++)
                if(tri[k].close(b.tri[m],e)){result[0]=tri[k].id;result[1]=b.tri[m].id;return true;}
            return false;
        }
        if(x.hi-x.lo>=y.hi-y.lo)
            return near(b,e,x.left,j,result)||near(b,e,x.right,j,result);
        return near(b,e,i,y.left,result)||near(b,e,i,y.right,result);
    }
};
extern "C" Mesh* create(int count,const V*v){
    auto*m=new Mesh(); m->tri.resize(count);
    for(int i=0;i<count;i++){
        auto&t=m->tri[i];t.id=i;
        for(int j=0;j<3;j++)t.p[j]=v[3*i+j];
        t.prep();
    }
    m->build(0,count);return m;
}
extern "C" void update(Mesh*m,const V*v){
    for(auto&t:m->tri){
        for(int j=0;j<3;j++)t.p[j]=v[3*t.id+j];
        t.prep();
    }
    for(int i=(int)m->nodes.size()-1;i>=0;i--){
        auto&n=m->nodes[i];
        if(n.left<0){
            n.box=m->tri[n.lo].box;
            for(int k=n.lo+1;k<n.hi;k++)n.box.grow(m->tri[k].box);
        }else{n.box=m->nodes[n.left].box;n.box.grow(m->nodes[n.right].box);}
    }
}
extern "C" int check(Mesh*a,Mesh*b,double e,int*r){return a->near(*b,e,0,0,r);}
extern "C" void release(Mesh*m){delete m;}

// Extrude each triangle along a straight insertion path. Use the same projection
// test as above, adding the three prism side normals and translation edge.
static bool separated(Box a,const Box& b,V move,double e) {
    for(int i=0;i<3;i++){
        a.lo[i]+=min(0.,move[i]);a.hi[i]+=max(0.,move[i]);
    }
    return a.clear(b,e);
}
static bool blocked(const Tri&a,const Tri&b,V move,double e){
    if(separated(a.box,b.box,move,e))return false;
    auto sep=[&](V axis){
        double d=dot(axis,axis);
        if(d<1.e-20)return false;
        double l=dot(a.p[0],axis),h=l,u=dot(b.p[0],axis),v=u;
        for(int i=1;i<3;i++){
            double r=dot(a.p[i],axis),s=dot(b.p[i],axis);
            l=min(l,r);h=max(h,r);u=min(u,s);v=max(v,s);
        }
        double m=dot(move,axis);
        l+=min(0.,m);h+=max(0.,m);
        double gap=max(l-v,u-h);
        return gap>0 && gap*gap>e*e*d;
    };
    if(sep(a.normal)||sep(b.normal))return false;
    for(int i=0;i<3;i++){
        if(sep(cross(move,a.edge[i]))||sep(cross(move,b.edge[i])))return false;
        if(sep(cross(a.normal,a.edge[i]))||sep(cross(b.normal,b.edge[i])))return false;
        for(int j=0;j<3;j++)if(sep(cross(a.edge[i],b.edge[j])))return false;
    }
    return true;
}
static bool pathhit(const Mesh&a,const Mesh&b,int i,int j,V move,double e) {
    const auto&x=a.nodes[i];const auto&y=b.nodes[j];
    if(separated(x.box,y.box,move,e))return false;
    if(x.left<0 && y.left<0){
        for(int k=x.lo;k<x.hi;k++)for(int m=y.lo;m<y.hi;m++)
            if(blocked(a.tri[k],b.tri[m],move,e))return true;
        return false;
    }
    if(x.hi-x.lo>=y.hi-y.lo)
        return pathhit(a,b,x.left,j,move,e)||pathhit(a,b,x.right,j,move,e);
    return pathhit(a,b,i,y.left,move,e)||pathhit(a,b,i,y.right,move,e);
}
extern "C" int insert_test(const Mesh*a,const Mesh*b,const V*move,double e) {
    return pathhit(*a,*b,0,0,*move,e);
}
