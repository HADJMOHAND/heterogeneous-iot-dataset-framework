
// =====================================================
// 1. Modules fondamentaux NS-3
// =====================================================
#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/buildings-module.h"
#include "ns3/applications-module.h"

// =====================================================
// 2. Modules de communication
// =====================================================

// LoRa
#include "ns3/lorawan-module.h"
#include "ns3/lora-radio-energy-model-helper.h"

// WiFi
#include "ns3/wifi-radio-energy-model-helper.h"

// 5G / mmWave
#include "ns3/mmwave-energy-helper.h"
#include "ns3/mmwave-radio-energy-model-enb-helper.h"

// Sigfox
#include "ns3/end-point-sigfox-phy.h"
#include "ns3/gateway-sigfox-phy.h"
#include "ns3/end-point-sigfox-mac.h"
#include "ns3/gateway-sigfox-mac.h"
#include "ns3/sigfox-helper.h"
#include "ns3/sigfoxperiodic-sender-helper.h"
#include "ns3/sigfoxforwarder-helper.h"
#include "ns3/sigfox-net-device.h"
#include "ns3/sigfox-radio-energy-model-helper.h"

// =====================================================
// 3. Modules réseau et simulation
// =====================================================
#include "ns3/ipv4-interface-container.h"
#include "ns3/ipv4-address.h"
#include "ns3/udp-socket-factory.h"
#include "ns3/ipv4-flow-classifier.h"
#include "ns3/flow-monitor-module.h"

// =====================================================
// 4. Modules énergie
// =====================================================
#include "ns3/energy-module.h"
#include "ns3/li-ion-energy-source.h"
#include "ns3/li-ion-energy-source-helper.h"
#include "ns3/sdc-energy-source.h"
#include "ns3/sdc-energy-source-helper.h"

// =====================================================
// 5. Modules graphiques et animation
// =====================================================
#include "ns3/netanim-module.h"

// =====================================================
// 6. Bibliothèques C++
// =====================================================
#include <algorithm>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <string>
#include <vector>




using namespace ns3;
using namespace lorawan;
using namespace sigfox;

uint32_t nbreNode = 50;                
double TotalTime = 1800.0;              
double areaSizeX = 200.0;                
double areaSizeY = 200.0; 



std::set<uint32_t> nodesAlreadyWrittenToCSV;
std::map<uint32_t, std::vector<std::pair<double, Vector>>> nodeTrajectory;
std::map<uint32_t, std::map<std::string, double>> nodeDistanceToAP;


Ipv4InterfaceContainer serverWifiInterface;
Ipv4InterfaceContainer server5GInterface;
Ptr<FlowMonitor>          wifiFlowMonitor;
Ptr<Ipv4FlowClassifier>   wifiFlowClassifier;


NodeContainer adhocNodes;

NetDeviceContainer sigfoxEndDevicesNetDevices;
NetDeviceContainer sigfoxGatewayNetDevices;
NodeContainer sigfoxgateways;
NodeContainer sigfoxendDevices;



std::map<uint32_t, double> nodeInitialEnergy; 
std::map<uint32_t, double> nodeSpeedMap;

WifiRadioEnergyModelHelper wifiRadioEnergyHelper;
LoraRadioEnergyModelHelper LoraradioEnergyHelper;
SigfoxRadioEnergyModelHelper sigfoxRadioEnergyHelper;
MmWaveRadioEnergyModelHelper nrEnergyHelper;

std::map<uint32_t, double> nodeActivationTime; // temps d'activation de chaque nœud
std::map<uint32_t, std::map<std::string, uint32_t>> nodeNetworkLoadAtActivation; 
std::map<std::string, uint32_t> activeNodesPerTech = {
    {"WiFi", 0},
    {"LoRa", 0},
    {"SigFox", 0}
 
};

static const double maxCapacity = 26640.0;  // 2000mAh * 3.7V * 3600
struct NsStats
{
    uint32_t packetsSent = 0;
    uint32_t packetsReceived = 0;
    double pdr = 0.0;
    double avgDelay = 0.0;
    double jitter = 0.0;  
    double remainingEnergy = 0.0;
    double batteryPercent  = 0.0;
    double energyConsumed  = 0.0;
    double energyPerPacket = 0.0;
    double ahpScore = 0.0;
    double distanceToAP = 0.0;
    double speed = 0.0; 
};

struct SigfoxStats
{
    uint32_t txPackets = 0;
    uint32_t rxPackets = 0;
    double pdr = 0.0;
    double avgDelay = 0.0;
    double jitter = 0.0;
    double remainingEnergy = 0.0;
    double batteryPercent  = 0.0;
    double energyConsumed  = 0.0;
    double energyPerPacket = 0.0;
    double distanceToAP = 0.0;
    double speed = 0.0; 
};



struct WifiStats
{
    uint32_t txPackets = 0;
    uint32_t rxPackets = 0;
    double pdr = 0.0;
    double avgDelay = 0.0;
    double jitter = 0.0;
    double remainingEnergy = 0.0;
    double batteryPercent  = 0.0;
    double energyConsumed  = 0.0;
    double energyPerPacket = 0.0;
    double ahpScore = 0.0;
    double distanceToAP = 0.0;
    double speed = 0.0; 
};

std::map<uint32_t, WifiStats> wifiStatsMap;
std::map<uint32_t, NsStats> nsStatsMap;
std::map<uint32_t, SigfoxStats> sigfoxStatsMap;

// Positions des points d'accès 
Vector wifiApPosition;    
Vector loraGwPosition;    
Vector sigfoxGwPosition;


std::map<std::string, double> GetDistancesToAll(Ptr<Node> node)
{
    std::map<std::string, double> distances;
    Ptr<MobilityModel> nodeMobility = node->GetObject<MobilityModel>();
    if (!nodeMobility) return distances;
    Vector nodePos = nodeMobility->GetPosition();

    auto computeDist = [&](Vector apPos) {
        double dx = nodePos.x - apPos.x;
        double dy = nodePos.y - apPos.y;
        double dz = nodePos.z - apPos.z;
        return std::sqrt(dx*dx + dy*dy + dz*dz);
    };

    distances["WiFi"] = computeDist(wifiApPosition);
    distances["LoRa"] = computeDist(loraGwPosition);
    distances["SigFox"] = computeDist(sigfoxGwPosition);

    return distances;
}


class DelayTag : public Tag
{
public:
    DelayTag() : m_txTime(Seconds(0)) {}
    void SetTxTime(Time t) { m_txTime = t; }
    Time GetTxTime() const { return m_txTime; }

    static TypeId GetTypeId(void)
    {
        static TypeId tid = TypeId("DelayTag")
            .SetParent<Tag>()
            .AddConstructor<DelayTag>();
        return tid;
    }

    virtual TypeId GetInstanceTypeId(void) const override
    {
        return GetTypeId();
    }

    virtual void Serialize(TagBuffer i) const override
    {
        int64_t t = m_txTime.GetNanoSeconds();
        i.Write((const uint8_t *)&t, sizeof(t));
    }

    virtual void Deserialize(TagBuffer i) override
    {
        int64_t t;
        i.Read((uint8_t *)&t, sizeof(t));
        m_txTime = NanoSeconds(t);
    }

    virtual uint32_t GetSerializedSize(void) const override
    {
        return sizeof(int64_t);
    }

    virtual void Print(std::ostream &os) const override
    {
        os << "TxTime=" << m_txTime.GetSeconds() << "s";
    }

private:
    Time m_txTime;
};
NS_LOG_COMPONENT_DEFINE ("HybridNetwork");


uint32_t packetsReceivedAtGateway = 0;
uint32_t totalLoraPacketsSent = 0;
uint32_t packetsReceivedAtNs = 0;
uint32_t packetsReceived = 0;
uint64_t totalBytesReceivedAtNetworkServer = 0;

std::map<uint32_t, uint64_t> totalBytesReceivedPerNodeAtNetworkServer;
std::map<uint32_t, uint32_t> packetsReceivedPerNodeAtNetworkServer;
std::map<uint32_t, Time> firstRxTimeAtNsMap;
std::map<uint32_t, Time> lastRxTimeAtNsMap;

std::map<uint32_t, uint32_t> sigfoxPacketsSent;    
std::map<uint32_t, uint32_t> sigfoxPacketsReceived; 


struct NodeTransmissionData {
  Time firstTxTime;
  Time lastTxTime;
  uint32_t payloadSize;
  uint32_t nodeId;
  bool firstTxRecorded = false;
  uint32_t packetsSent;
  double interval;
  double initialEnergy;
  double remainingEnergy;
  double consumedEnergy; 
  double batteryPercent; 
};


struct PacketLogEntry {
  Time timestamp;
  std::string event; // "Tx" ou "Rx"
  uint32_t nodeId;
  uint32_t packetId; 
};


std::vector<PacketLogEntry> packetLog;
uint32_t globalPacketCounter = 0; 

struct PacketTracking {
  uint32_t packetId;
  uint32_t nodeId;
  Time txTime;
  Time rxTime;
  double delay;
  bool received;
};
std::map<uint32_t, PacketTracking> packetTrackingMap; // Clé = packetId
uint32_t nextPacketId = 0;

struct PacketRecord {
  uint32_t globalPacketId;  // ID unique global
  uint32_t nodePacketId;    // ID séquentiel par nœud
  uint32_t nodeId;          // ID du nœud émetteur
  Time txTime;              // Moment d'émission
  Time rxTime;              // Moment de réception
  double delay;             // Délai calculé (rxTime - txTime)
  bool received;            // Si le paquet a été reçu
};

std::map<uint32_t, double> remainingEnergy;
std::map<uint32_t, double> consumedEnergy;

// Structures de stockage
std::map<uint32_t, std::vector<PacketRecord>> packetRecords;  // Clé = globalPacketId
std::map<uint32_t, uint32_t> nodePacketCounters;
std::map<uint32_t, uint32_t> sigfoxNodePacketCounters;
std::map<uint32_t, std::vector<PacketRecord>> sigfoxPacketRecords; 
std::map<uint32_t, bool> mobilityInstalled;

struct PacketDelayInfo {
  Time txTime;
  Time rxTime;
  uint32_t nodeId;
  uint32_t packetId;
  double delay; // en secondes
};
std::map<uint32_t, uint32_t> totalTxPackets;
std::vector<PacketDelayInfo> packetDelays;
std::map<uint32_t, NodeTransmissionData> nodeEnergyMap;
std::map<uint32_t, uint32_t> packetsReceivedPerNode;  
std::map<LoraDeviceAddress, uint32_t> deviceAddressToNodeId;
std::map<uint32_t, uint32_t> packetsSentPerNode;  

std::map<uint32_t, uint32_t> totalRxPackets;
uint32_t totalPacketsReceivedAtGateway = 0;



struct NodeInterface
{
    uint32_t nodeId;
    std::string tech; 
};

std::map<Ipv4Address, NodeInterface> ipToNodeInterface;



/////////////////////////////////////////////////////////////////////////////////
////////////////////////TRACE ENERGY///////////////////////////////////////////
std::set<uint32_t> energyTraceConnected;
energy::EnergySourceContainer energySources ;
void OnRemainingEnergy(
    uint32_t nodeId,
    std::string tech,
    double oldEnergy,
    double newEnergy
)
{
    if (nodeInitialEnergy.find(nodeId) == nodeInitialEnergy.end())
    {
        nodeInitialEnergy[nodeId] = oldEnergy;
    }

    double initE = nodeInitialEnergy[nodeId];

    nodeEnergyMap[nodeId].remainingEnergy = newEnergy;
    nodeEnergyMap[nodeId].consumedEnergy  = initE - newEnergy;
    
  
    nodeEnergyMap[nodeId].batteryPercent  = (newEnergy / maxCapacity) * 100.0;
}

void OnTotalEnergyConsumption(
    uint32_t nodeId,
    std::string tech,
    double oldEnergy,
    double newEnergy
)
{
    NS_LOG_INFO("[TotalConsumption] Node " << nodeId << " total consumed: " << newEnergy << " J");
}


//////////////////////////////////////////////////////////////////////////
// ///////Applications Client et serveur /////////////////////////////////
// -------------------------
uint16_t portHVAC        = 60;
uint16_t portLight       = 90;
uint16_t portEmergency   = 10;
uint16_t portSurveillance= 127;
uint16_t portVoIP        = 300;
uint16_t portVR          = 400;


 // -------------------------
// 2️⃣ Configuration des applications
// -------------------------

/* ================= HVAC ================= */
// 1 paquet / 4 min = 240 s, durée 60 min = 3600 s
double hvacPeriodSeconds = 240.0;
uint32_t hvacPacketSize = 60;
double hvacDuration = 3600.0;

/* ================= LIGHTING ================= */
// 1 paquet / 8 min = 480 s, durée 60 min = 3600 s
double lightPeriodSeconds =480.0;
uint32_t lightPacketSize = 30;
double lightDuration = 3600.0;

/* ================= EMERGENCY ================= */
// 1 paquet / 30 s, durée 10 min = 600 s
double emergencyPeriodSeconds = 30.0;
uint32_t emergencyPacketSize = 127;
double emergencyDuration = 600.0;

/* ================= SURVEILLANCE CAMERAS ================= */
// 99 paquets / seconde => période = 1 / 99 ≈ 0.0101 s
double surveillancePeriodSeconds = 1.0 / 99.0;
uint32_t surveillancePacketSize = 127;
double surveillanceDuration = 300.0; // 5 min = 300 s

/* ================= VR/AR ================= */
// 197 paquets / seconde => période = 1 / 197 ≈ 0.00508 s
double vrarPeriodSeconds = 1.0 / 197.0;
uint32_t vrarPacketSize = 127;
double vrarDuration = 180.0; // 3 min = 300 s

/* ================= VOIP ================= */
// 16 paquets / seconde => période = 1 / 16 = 0.0625 s
double voipPeriodSeconds = 1.0 / 16.0;
uint32_t voipPacketSize = 127;
double voipDuration = 300.0; // 5 min = 300 s


enum AppType
{
    APP_HVAC,
    APP_LIGHT,
    APP_EMERGENCY,
    APP_SURVEILLANCE,
    APP_VOIP,
    APP_VR_AR
    
};

struct AppConfig
{
    AppType type;
    double period;
    uint32_t packetSize;
    uint16_t port;
};


uint32_t ConvertTechToId(const std::string& tech)
{
    if (tech == "WiFi") return 0;
    if (tech == "LoRa") return 1;
    if (tech == "SigFox") return 2;
   
    
    return 999; 
}

uint32_t ConvertAppToId(const std::string& app)
{
    if (app == "HVAC")        return 0;
    if (app == "LIGHT")       return 1;
    if (app == "EMERGENCY")   return 2;
    if (app == "SURVEILLANCE")   return 3;
    if (app == "VOIP")        return 4;
    if (app == "VR/AR") return 5;
    return 999;
}
// Fonction pour choisir aléatoirement une application
AppConfig SelectRandomApplication()
{
    // VÉRIFICATION CRITIQUE
    Ptr<UniformRandomVariable> randomVar = CreateObject<UniformRandomVariable>();
    if (!randomVar) {
        NS_FATAL_ERROR("Failed to create UniformRandomVariable");
        // Fallback sécurisé
        return { APP_HVAC, hvacPeriodSeconds, hvacPacketSize, portHVAC };
    }

    uint32_t choice = randomVar->GetInteger(0, 5); 

    switch (choice)
    {
        case 0:
            return { APP_HVAC, hvacPeriodSeconds, hvacPacketSize, portHVAC };
        case 1:
            return { APP_LIGHT, lightPeriodSeconds, lightPacketSize, portLight };
        case 3:
            return { APP_SURVEILLANCE, surveillancePeriodSeconds, surveillancePacketSize, portSurveillance };
        case 2:
            return { APP_EMERGENCY, emergencyPeriodSeconds, emergencyPacketSize, portEmergency };    
        case 4:
            return { APP_VOIP, voipPeriodSeconds, voipPacketSize, portVoIP };
        case 5:
            return { APP_VR_AR, vrarPeriodSeconds, vrarPacketSize, portVR };
      
    }
}
 
ApplicationContainer clientApps;

// Helper function to create UDP client
ApplicationContainer CreateUdpClient(
    NodeContainer nodes,
    Ipv4Address serverAddress,
    uint16_t port,
    uint32_t packetSize,
    double interval,
    Time startTime,
    Time stopTime)
{
    UdpClientHelper client(serverAddress, port);
    client.SetAttribute("MaxPackets", UintegerValue(4294967295u)); // essentially unlimited
    client.SetAttribute("Interval", TimeValue(Seconds(interval)));
    client.SetAttribute("PacketSize", UintegerValue(packetSize));

    ApplicationContainer apps = client.Install(nodes);
    
    return apps;
}

ApplicationContainer InstallMultiAppUdpServers(Ptr<Node> serverNode)
{
  ApplicationContainer serverApps;

 

  UdpServerHelper hvacServer(portHVAC);
  UdpServerHelper lightServer(portLight);
  UdpServerHelper emergencyServer(portEmergency);
  UdpServerHelper surveillanceServer(portSurveillance);
  UdpServerHelper voipServer(portVoIP);
  UdpServerHelper vrServer (portVR);

  serverApps.Add(hvacServer.Install(serverNode));
  serverApps.Add(lightServer.Install(serverNode));
  serverApps.Add(emergencyServer.Install(serverNode));
  serverApps.Add(surveillanceServer.Install(serverNode));
  serverApps.Add(voipServer.Install(serverNode));
  serverApps.Add(vrServer.Install(serverNode));

  serverApps.Start(Seconds(0.0));
  serverApps.Stop(Seconds(TotalTime));

  // 🔍 Logs détaillés
  NS_LOG_INFO("UDP HVAC Server installed on node " << serverNode->GetId()
              
               << " | Port: " << portHVAC);

  NS_LOG_INFO("UDP LIGHT Server installed on node " << serverNode->GetId()
            
               << " | Port: " << portLight);
NS_LOG_INFO("UDP EMERGENCY Server installed on node " << serverNode->GetId()
               
               << " | Port: " << portEmergency);

  NS_LOG_INFO("UDP Surveillance Server installed on node " << serverNode->GetId()
              
               << " | Port: " << portSurveillance);

  NS_LOG_INFO("UDP VOIP Server installed on node " << serverNode->GetId()
               
               << " | Port: " << portVoIP);
NS_LOG_INFO("UDP VR Server installed on node " << serverNode->GetId()
               
               << " | Port: " << portVR);

  return serverApps;
}

// Fonction générique pour créer et lancer une application PeriodicSender
ApplicationContainer CreatePeriodicApp
    (NodeContainer nodes,
     double periodSeconds,
     uint32_t packetSize, 
     Time startTime , 
     Time stopTime )
{
    // Create the periodic sender helper
    PeriodicSenderHelper appHelper;
    appHelper.SetPeriod(Seconds(periodSeconds));
    appHelper.SetPacketSize(packetSize);

    // Install the application on the nodes
    ApplicationContainer app = appHelper.Install(nodes);
    
    // Set the start and stop times for the application
    app.Start((startTime));
    app.Stop((stopTime));

    return app;
}
ApplicationContainer globalAllApps;



int SelectStrategy = 1;
int BDPF = 1; // bidirectional frequency

ApplicationContainer CreatePeriodicsigfoxApp
    (NodeContainer nodes,
     double periodSeconds,
     uint32_t packetSize, 
     Time startTime , 
     Time stopTime )
{
    // Create the periodic sender helper
    SigFoxPeriodicSenderHelper  sigfoxappHelper;
    sigfoxappHelper.SetPeriod(Seconds(periodSeconds));
    sigfoxappHelper.SetPacketSize(packetSize);
    //sigfoxappHelper.SelectTransmissionStrategy(SelectStrategy);
    sigfoxappHelper.SelectBDPFrequency(BDPF);

    // Install the application on the nodes
    ApplicationContainer sigfoxapp = sigfoxappHelper.Install(nodes);
    
    // Set the start and stop times for the application
    sigfoxapp.Start((startTime));
    sigfoxapp.Stop((stopTime));

    return sigfoxapp;
}


 


/////////////////////////////////////////////////////////////////////////////////////// 
  ///////////////////////////////////TRACE LoRa /////////////////////////////////////////  
  void OnPacketTxLora(uint32_t nodeId)
  {
      Time now = Simulator::Now();
  
      double initE          = nodeInitialEnergy.count(nodeId) 
                          ? nodeInitialEnergy[nodeId] 
                          : maxCapacity;
  double remainingEnergy = nodeEnergyMap[nodeId].remainingEnergy;
  double consumedEnergy  = nodeEnergyMap[nodeId].consumedEnergy;
  

  double initialPct     = (initE / maxCapacity) * 100.0;
  double remainingPct   = (remainingEnergy / maxCapacity) * 100.0;
  uint32_t nodePacketId = ++nodePacketCounters[nodeId];
  
      // 📦 Enregistrement
      PacketRecord record;
      record.nodePacketId = nodePacketId;
      record.nodeId       = nodeId;
      record.txTime       = now;
      record.received     = false;
      packetRecords[nodeId].push_back(record);
  
      // 📊 Stats
      auto& nodeData = nodeEnergyMap[nodeId];
      if (!nodeData.firstTxRecorded)
      {
          nodeData.firstTxTime     = now;
          nodeData.firstTxRecorded = true;
      }
      nodeData.lastTxTime = now;
      nodeData.packetsSent++;
      nsStatsMap[nodeId].packetsSent++;
  
      std::cout << std::fixed << std::setprecision(6);
      std::cout << "⚡ [LoRa TX] Node "  << nodeId
            << " | Time: "           << now.GetSeconds()  << " s"
            << " | LocalPkt#: "      << nodePacketId
            << " | InitEnergy: "     << initE             << " J"
            << " ("  << initialPct   << " %)"
            << " | Remaining: "      << remainingEnergy   << " J"
            << " ("  << remainingPct << " %)"             // ✅ par rapport au max
            << " | Consumed: "       << consumedEnergy    << " J"
            << std::endl;
  }
  
  
std::map<std::pair<uint32_t, uint32_t>, uint64_t> nodeSeqToUid;
// clé = {nodeId, seqNum NS-3}, valeur = UID original TX


struct SigfoxForwardHeader : public Header
{
    uint32_t nodeId;
    uint64_t txTimeNs; 
    

    static TypeId GetTypeId()
    {
        static TypeId tid = TypeId("SigfoxForwardHeader")
            .SetParent<Header>()
            .AddConstructor<SigfoxForwardHeader>();
        return tid;
    }
    TypeId GetInstanceTypeId() const override { return GetTypeId(); }
    uint32_t GetSerializedSize() const override { return 12; } // 4 + 8 bytes
    void Serialize(Buffer::Iterator start) const override
    {
        start.WriteHtonU32(nodeId);
        start.WriteHtonU64(txTimeNs);
    }
    uint32_t Deserialize(Buffer::Iterator start) override
    {
        nodeId    = start.ReadNtohU32();
        txTimeNs  = start.ReadNtohU64();
        return 12;
    }
    void Print(std::ostream& os) const override
    {
        os << "SigfoxFwd nodeId=" << nodeId << " txNs=" << txTimeNs;
    }
};

void OnPacketsigfoxTx(uint32_t nodeId)
{
    Time now = Simulator::Now();

    double initE           = nodeInitialEnergy.count(nodeId)
                           ? nodeInitialEnergy[nodeId] : maxCapacity;
    double remainingEnergy = nodeEnergyMap[nodeId].remainingEnergy;
    double consumedEnergy  = nodeEnergyMap[nodeId].consumedEnergy;
    double initialPct      = (initE / maxCapacity) * 100.0;
    double remainingPct    = (remainingEnergy / maxCapacity) * 100.0;

    uint32_t nodePacketId = ++sigfoxNodePacketCounters[nodeId]; 

    PacketRecord record;
    record.nodeId       = nodeId;
    record.nodePacketId = nodePacketId;
    record.txTime       = now;
    record.received     = false;
    sigfoxPacketRecords[nodeId].push_back(record); 

    auto& nodeData = nodeEnergyMap[nodeId];
    if (!nodeData.firstTxRecorded)
    {
        nodeData.firstTxTime     = now;
        nodeData.firstTxRecorded = true;
    }
    nodeData.lastTxTime = now;

    sigfoxPacketsSent[nodeId]++; // compteur Sigfox

    std::cout << std::fixed << std::setprecision(6);
    std::cout << "📡 [Sigfox TX] Node " << nodeId
              << " | Time: "            << now.GetSeconds()  << " s"
              << " | LocalPkt#: "       << nodePacketId
              << " | InitEnergy: "      << initE             << " J"
              << " ("  << initialPct    << " %)"
              << " | Remaining: "       << remainingEnergy   << " J"
              << " ("  << remainingPct  << " %)"
              << " | Consumed: "        << consumedEnergy    << " J"
              << std::endl;
}

void ForwardSigfoxToServer(Ptr<Packet> packet, uint32_t gwId, 
    uint32_t nodeId, Time txTime)
{
Ipv4Address serverIp      = serverWifiInterface.GetAddress(0);
uint16_t sigfoxServerPort = 9002;

// Ajouter header avec métadonnées
SigfoxForwardHeader fwdHdr;
fwdHdr.nodeId   = nodeId;
fwdHdr.txTimeNs = txTime.GetNanoSeconds();
packet->AddHeader(fwdHdr);

Ptr<Node>   gwNode = sigfoxgateways.Get(gwId);
Ptr<Socket> socket = Socket::CreateSocket(gwNode,
     UdpSocketFactory::GetTypeId());

InetSocketAddress remote(serverIp, sigfoxServerPort);
socket->Connect(remote);
socket->Send(packet);
socket->Close();

NS_LOG_UNCOND("Sigfox GW " << gwId
<< " forwarded packet (node " << nodeId
<< ") to server at " << serverIp);
}
void OnPacketsigfoxRx(std::string context, Ptr<const Packet> packet)
{
    Time now      = Simulator::Now();
    uint32_t gwId = std::stoi(context);

   
Ptr<Packet> pktCopy = packet->Copy();
sigfox::SigfoxMacHeader macHeader;


if (pktCopy->PeekHeader(macHeader) == 0)
{
    NS_LOG_WARN("[Sigfox RX] SigfoxMacHeader introuvable dans le paquet !");
    return; 
}

uint32_t nodeId = macHeader.GetNodeId();
    uint32_t packetSize = packet->GetSize();

    // Récupérer txTime depuis sigfoxPacketRecords
    Time txTime = now;
    if (sigfoxPacketRecords.count(nodeId))
    {
        auto& records = sigfoxPacketRecords[nodeId];
        for (auto it = records.rbegin(); it != records.rend(); ++it)
        {
            if (!it->received)
            {
                txTime = it->txTime;
                break;
            }
        }
    }
    else
    {
        NS_LOG_WARN("[Sigfox RX] No Tx record for node " << nodeId);
        return;
    }

    double gwDelay = (now - txTime).GetSeconds();

    double remainingE   = nodeEnergyMap[nodeId].remainingEnergy;
    double remainingPct = (remainingE / maxCapacity) * 100.0;

    std::cout << std::fixed << std::setprecision(6);
    std::cout << "📡 [Sigfox GW " << gwId << "] Node " << nodeId
              << " | Time: "      << now.GetSeconds() << " s"
              << " | GW Delay: "  << gwDelay          << " s"
              << " | Size: "      << packetSize        << " B"
              << " | Remaining: " << remainingE        << " J"
              << " ("             << remainingPct      << " %)"
              << std::endl;

    Ptr<Packet> fwdPkt = packet->Copy();
    Simulator::ScheduleNow(&ForwardSigfoxToServer, fwdPkt, gwId, nodeId, txTime);

   
}

void TraceRxSigfoxServer(Ptr<const Packet> packet,
    const Address& from,
    const Address& to)
{
    Time now = Simulator::Now();
    Ptr<Packet> pkt = packet->Copy();

    SigfoxForwardHeader fwdHdr;
    if (!pkt->RemoveHeader(fwdHdr))
    {
        NS_LOG_WARN("[Sigfox Server] Failed to read SigfoxForwardHeader");
        return;
    }

    uint32_t nodeId = fwdHdr.nodeId;
    Time txTime     = NanoSeconds(fwdHdr.txTimeNs);
    double delay    = (now - txTime).GetSeconds();

    bool matched  = false;
    bool isDuplic = false;

    if (sigfoxPacketRecords.count(nodeId))
    {
        auto& records = sigfoxPacketRecords[nodeId];
        for (auto it = records.rbegin(); it != records.rend(); ++it)
        {
            // ✅ Identifier le record par txTime exact
            if (it->txTime.GetNanoSeconds() == fwdHdr.txTimeNs)
            {
                if (it->received)
                {
                    // Replica déjà compté → ignorer silencieusement
                    isDuplic = true;
                }
                else
                {
                    it->rxTime   = now;
                    it->delay    = delay;
                    it->received = true;
                    matched      = true;
                    sigfoxPacketsReceived[nodeId]++;
                }
                break;
            }
        }
    }

    if (isDuplic) return; 

    if (!matched)
        NS_LOG_WARN("[Sigfox Server] No TX record found for node "
                    << nodeId << " txTime=" << txTime.GetSeconds());

    std::cout << std::fixed << std::setprecision(6);
    std::cout << "🖥️  [Sigfox SERVER] Node "  << nodeId
              << " | TX Time: "               << txTime.GetSeconds() << " s"
              << " | RX Time: "               << now.GetSeconds()    << " s"
              << " | E2E Delay: "             << delay               << " s"
              << " (" << delay * 1000.0       << " ms)"
              << " | Matched: "               << (matched ? "✅" : "❌")
              << " | RX Total: "              << sigfoxPacketsReceived[nodeId]
              << " / TX Total: "              << sigfoxPacketsSent[nodeId]
              << " | Size: "                  << packet->GetSize()   << " B"
              << std::endl;
}

void OnWifiPacketTxApp(uint32_t nodeId, Ptr<const Packet> packet)
{
    Time now = Simulator::Now();

    double initE          = nodeInitialEnergy.count(nodeId) 
    ? nodeInitialEnergy[nodeId] 
    : maxCapacity;
double remainingEnergy = nodeEnergyMap[nodeId].remainingEnergy;
double consumedEnergy  = nodeEnergyMap[nodeId].consumedEnergy;
double initialPct     = (initE / maxCapacity) * 100.0;
double remainingPct   = (remainingEnergy / maxCapacity) * 100.0;
uint32_t nodePacketId = ++nodePacketCounters[nodeId];

    
    wifiStatsMap[nodeId].txPackets++;
    
    auto& nodeData = nodeEnergyMap[nodeId];
    if (!nodeData.firstTxRecorded)
    {
        nodeData.firstTxTime     = now;
        nodeData.firstTxRecorded = true;
    }
    nodeData.lastTxTime = now;
    nodeData.packetsSent++;

    std::cout << std::fixed << std::setprecision(6);
    std::cout << "⚡ [WFI TX] Node "  << nodeId
    << " | Time: "           << now.GetSeconds()  << " s"
    << " | LocalPkt#: "      << nodePacketId
    << " | InitEnergy: "     << initE             << " J"
    << " ("  << initialPct   << " %)"
    << " | Remaining: "      << remainingEnergy   << " J"
    << " ("  << remainingPct << " %)"            
    << " | Consumed: "       << consumedEnergy    << " J"
    << std::endl;
}


    void ReceiveAtNetworkServer(Ptr<const Packet> packet) {
        Time now = Simulator::Now();
        packetsReceivedAtNs++;
    
        Ptr<Packet> packetCopy = packet->Copy();
    
        // Extraction des en-têtes LoRaWAN
        LorawanMacHeader macHdr;
        LoraFrameHeader frameHdr;
    
        if (!packetCopy->RemoveHeader(macHdr)) return;
        if (!packetCopy->RemoveHeader(frameHdr)) return;
    
        LoraDeviceAddress deviceAddr = frameHdr.GetAddress();
    
        if (deviceAddressToNodeId.find(deviceAddr) == deviceAddressToNodeId.end()) {
            NS_LOG_INFO("Unknown device received at Network Server "
                        << "(Device Address: " << deviceAddr.Print() << ")");
            return;
        }
    
        uint32_t nodeId = deviceAddressToNodeId[deviceAddr];
        uint32_t packetSize = packet->GetSize();
    
        
    
        
        packetLog.push_back({now, "RxAtNS", nodeId, globalPacketCounter++});
    
        if (firstRxTimeAtNsMap.find(nodeId) == firstRxTimeAtNsMap.end()) {
            firstRxTimeAtNsMap[nodeId] = now;
        }
        lastRxTimeAtNsMap[nodeId] = now;
    
        packetsReceivedPerNodeAtNetworkServer[nodeId]++;
    
        // Log détaillé
        NS_LOG_INFO("Network Server received packet from node ID " << nodeId
                   
                    << ", Device Address: " << deviceAddr.Print() << ")"
                    << ", total received at NS: " << packetsReceivedAtNs);
    
        // Traitement des délais (corrélation avec les transmissions)
        if (packetRecords.count(nodeId)) {
            auto& records = packetRecords[nodeId];
            for (auto it = records.rbegin(); it != records.rend(); ++it) {
                if (!it->received) {
                    it->rxTime = now;
                    it->delay = (now - it->txTime).GetSeconds();
                    it->received = true;
                    NS_LOG_INFO("Packet " << it->nodePacketId 
                                << " from node " << nodeId
                                << " received at Network Server at " 
                                << std::fixed << std::setprecision(6) 
                                << now.GetSeconds() << "s"
                                << " (end-to-end delay: " << it->delay << "s)");
                    break;
                }
            }
        }
    }
   
   
  


std::map<uint32_t, std::string> nodeTechMap; // ex: nodeTechMap[nodeId] = "LoRa" ou "5G"
std::map<uint32_t, std::string> nodeAppMap;  // ex: nodeAppMap[nodeId] = "HVAC"
std::map<uint32_t, uint32_t> nodeTechIdMap;
std::map<uint32_t, uint32_t> nodeAppIdMap;
std::map<uint32_t, double> nodeStopTime;
ApplicationContainer allApps;
Ptr<FlowMonitor> monitor;
FlowMonitorHelper flowmon;


std::string GetAppName(AppType type) {
    switch (type) {
        case APP_HVAC:   return "HVAC";
        case APP_LIGHT:  return "LIGHT";
        case APP_EMERGENCY: return "EMERGENCY";
        case APP_SURVEILLANCE: return "SURVEILLANCE";
        case APP_VOIP:   return "VOIP";
        case APP_VR_AR:   return "VR";
        default:         return "Unknown";
    }
}



Ptr<UniformRandomVariable> techSelector;

struct ManualMobilityState
{
    Vector velocity;         // vecteur vitesse courant (VOIP / VR-AR)
    Vector waypointTarget;   // cible courante (EMERGENCY)
    bool   isPaused = false;
    Time   pauseUntil = Seconds(0);
};
std::map<uint32_t, ManualMobilityState> manualMobilityState;
std::map<uint32_t, AppType> nodeAppTypeMap;

static const Time kMobilityUpdateStep = Seconds(1.0);


void UpdateManualMobility(uint32_t nodeId)
{
    Ptr<Node> node = NodeList::GetNode(nodeId);
    if (!node) return;

    auto stateIt = manualMobilityState.find(nodeId);
    auto appIt   = nodeAppTypeMap.find(nodeId);
    if (stateIt == manualMobilityState.end() || appIt == nodeAppTypeMap.end())
        return; 

    ManualMobilityState& state = stateIt->second;
    AppType appType = appIt->second;

    Ptr<ConstantPositionMobilityModel> model = node->GetObject<ConstantPositionMobilityModel>();
    if (!model) return;

    Vector pos = model->GetPosition();
    double dt  = kMobilityUpdateStep.GetSeconds();
    Vector newPos = pos;
    double speed = 0.0;

    if (appType == APP_VOIP)
    {
        newPos.x = pos.x + state.velocity.x * dt;
        newPos.y = pos.y + state.velocity.y * dt;

        if (newPos.x < 0.0 || newPos.x > areaSizeX)
        { state.velocity.x = -state.velocity.x; newPos.x = pos.x + state.velocity.x * dt; }
        if (newPos.y < 0.0 || newPos.y > areaSizeY)
        { state.velocity.y = -state.velocity.y; newPos.y = pos.y + state.velocity.y * dt; }
        newPos.z = 1.2;
        speed = std::sqrt(state.velocity.x * state.velocity.x + state.velocity.y * state.velocity.y);
    }
    else if (appType == APP_VR_AR)
    {
        Ptr<UniformRandomVariable> rv = CreateObject<UniformRandomVariable>();
        double angleNoise    = rv->GetValue(-0.3, 0.3);
        double currentAngle  = std::atan2(state.velocity.y, state.velocity.x) + angleNoise;
        double currentSpeed  = std::sqrt(state.velocity.x * state.velocity.x + state.velocity.y * state.velocity.y);
        currentSpeed = std::max(0.3, std::min(0.8, currentSpeed + rv->GetValue(-0.05, 0.05)));

        state.velocity = Vector(currentSpeed * std::cos(currentAngle),
                                 currentSpeed * std::sin(currentAngle), 0.0);

        newPos.x = std::clamp(pos.x + state.velocity.x * dt, 0.0, areaSizeX);
        newPos.y = std::clamp(pos.y + state.velocity.y * dt, 0.0, areaSizeY);
        newPos.z = 2.0;
        speed = currentSpeed;
    }
  else if (appType == APP_EMERGENCY)
{
    if (state.isPaused)
    {
        if (Simulator::Now() >= state.pauseUntil)
            state.isPaused = false;
        speed = 0.0;
    }
    else
    {
        Vector dir = Vector(state.waypointTarget.x - pos.x, state.waypointTarget.y - pos.y, 0.0);
        double dist = std::sqrt(dir.x * dir.x + dir.y * dir.y);
        double currentSpeed = std::sqrt(state.velocity.x * state.velocity.x
                                       + state.velocity.y * state.velocity.y);
        if (currentSpeed < 1e-3) currentSpeed = 13.85; 
        Ptr<UniformRandomVariable> speedNoise = CreateObject<UniformRandomVariable>();
        currentSpeed = std::clamp(currentSpeed + speedNoise->GetValue(-0.3, 0.3), 11.1, 16.6);
        double stepSpeed = currentSpeed;

        if (dist < stepSpeed * dt)
        {
            newPos = state.waypointTarget;
            state.isPaused   = true;
            state.pauseUntil = Simulator::Now() + Seconds(1.0);

            Ptr<UniformRandomVariable> xy = CreateObject<UniformRandomVariable>();
            state.waypointTarget = Vector(xy->GetValue(0.0, areaSizeX), xy->GetValue(0.0, areaSizeY), 1.2);
            speed = 0.0;
        }
        else
        {
            double ux = dir.x / dist, uy = dir.y / dist;
            newPos.x = pos.x + ux * stepSpeed * dt;
            newPos.y = pos.y + uy * stepSpeed * dt;
            newPos.z = 1.2;
            speed = stepSpeed;
            state.velocity = Vector(ux * stepSpeed, uy * stepSpeed, 0.0); 
        }
    }
}
              
           
    nodeSpeedMap[nodeId] = speed;
    model->SetPosition(newPos);

    Simulator::Schedule(kMobilityUpdateStep, &UpdateManualMobility, nodeId);
}

void SetMobilityBasedOnApp(Ptr<Node> node, AppType appType)
{
    uint32_t nodeId = node->GetId();

    Ptr<ConstantPositionMobilityModel> model =
        node->GetObject<ConstantPositionMobilityModel>();

    if (!model)
    {
        NS_LOG_UNCOND("[ERROR] Node " << nodeId << " sans ConstantPositionMobilityModel !");
        return;
    }

    nodeAppTypeMap[nodeId] = appType;

    if (appType == APP_VOIP || appType == APP_VR_AR || appType == APP_EMERGENCY)
    {
        ManualMobilityState state;
        Ptr<UniformRandomVariable> angleRv = CreateObject<UniformRandomVariable>();
        double angle = angleRv->GetValue(0.0, 2 * M_PI);

        double speed = 0.0;
        if (appType == APP_VOIP)
            speed = CreateObject<UniformRandomVariable>()->GetValue(1.1, 1.7);
        else if (appType == APP_VR_AR)
            speed = CreateObject<UniformRandomVariable>()->GetValue(0.3, 0.8);
        else // EMERGENCY
            speed = CreateObject<UniformRandomVariable>()->GetValue(11.1, 16.6);

        state.velocity = Vector(speed * std::cos(angle), speed * std::sin(angle), 0.0);

        if (appType == APP_EMERGENCY)
        {
            Ptr<UniformRandomVariable> xy = CreateObject<UniformRandomVariable>();
            state.waypointTarget = Vector(xy->GetValue(0.0, areaSizeX), xy->GetValue(0.0, areaSizeY), 1.2);
        }

        manualMobilityState[nodeId] = state;

        // La position de départ 
        Simulator::Schedule(kMobilityUpdateStep, &UpdateManualMobility, nodeId);
    }
    else
    {
        // HVAC / LIGHT / SURVEILLANCE : stationnaire, p
        nodeSpeedMap[nodeId] = 0.0;
    }
}

    

void OnCourseChangeDirect(uint32_t nodeId, Ptr<const MobilityModel> mobility)
{
    std::string appName = nodeAppMap[nodeId];
    Vector posVec = mobility->GetPosition();

 
    NS_LOG_UNCOND("[COURSE CHANGE] Node " << nodeId << " (" << appName
                  << ") pos=(" << posVec.x << ", " << posVec.y
                  << ") speed=" << nodeSpeedMap[nodeId]);
}
void OnAppStop(uint32_t nodeId, std::string techName)
{
 double stopTime = Simulator::Now().GetSeconds();

   
    const double simEndSec = TotalTime;          // ou simulationEnd.GetSeconds()
    if (stopTime >= simEndSec - 0.05)            // tolerance 50 ms
        stopTime = simEndSec;
    nodeStopTime[nodeId] = stopTime;
    activeNodesPerTech[techName]--;

    double initE           = nodeInitialEnergy.count(nodeId)
                           ? nodeInitialEnergy[nodeId] : maxCapacity;
    double remainingEnergy = nodeEnergyMap[nodeId].remainingEnergy;
    double consumedEnergy  = nodeEnergyMap[nodeId].consumedEnergy;
    double initialPct      = (initE           / maxCapacity) * 100.0;
    double remainingPct    = (remainingEnergy / maxCapacity) * 100.0;

    std::string tech = nodeTechMap.count(nodeId) ? nodeTechMap[nodeId] : "Unknown";
    std::string app  = nodeAppMap.count(nodeId)  ? nodeAppMap[nodeId]  : "Unknown";

    double activationTime = nodeActivationTime.count(nodeId)
                          ? nodeActivationTime[nodeId] : 0.0;
    double nodeSpeed      = nodeSpeedMap.count(nodeId)
                          ? nodeSpeedMap[nodeId]        : 0.0;

 
    double distWiFi   = 0.0;
    double distLoRa   = 0.0;
    double distSigFox = 0.0;

    if (nodeDistanceToAP.count(nodeId))
    {
        // On extrait directement depuis la map imbriquée stockée globalement
        distWiFi   = nodeDistanceToAP[nodeId].count("WiFi")   ? nodeDistanceToAP[nodeId]["WiFi"]   : 0.0;
        distLoRa   = nodeDistanceToAP[nodeId].count("LoRa")   ? nodeDistanceToAP[nodeId]["LoRa"]   : 0.0;
        distSigFox = nodeDistanceToAP[nodeId].count("SigFox") ? nodeDistanceToAP[nodeId]["SigFox"] : 0.0;
    }
    // =================================================================

    uint32_t tx = 0, rx = 0;
    double pdr = 0.0, delayMs = 0.0, jitterMs = 0.0, energyPerPacket = 0.0;

    auto computeDelayJitter = [](const std::vector<PacketRecord>& records,
                                  double& outDelay, double& outJitter)
    {
        std::vector<double> delays;
        for (const auto& r : records)
            if (r.received) delays.push_back(r.delay);

        if (delays.empty()) { outDelay = 0.0; outJitter = 0.0; return; }

        double sum = 0.0;
        for (double d : delays) sum += d;
        outDelay = sum / delays.size();

        if (delays.size() > 1)
        {
            double jsum = 0.0;
            for (size_t i = 1; i < delays.size(); ++i)
                jsum += std::abs(delays[i] - delays[i - 1]);
            outJitter = jsum / (delays.size() - 1);
        }
        else outJitter = 0.0;
    };

    /* ================= Stats par tech ================= */
    if (tech == "LoRa")
    {
        tx = packetsReceivedPerNodeAtNetworkServer.count(nodeId)  
           ? nodeEnergyMap[nodeId].packetsSent : 0;
        rx = packetsReceivedPerNodeAtNetworkServer.count(nodeId)
           ? packetsReceivedPerNodeAtNetworkServer[nodeId] : 0;
        pdr = (tx > 0) ? (double)rx / tx * 100.0 : 0.0;

        if (packetRecords.count(nodeId))
        {
            double d = 0.0, j = 0.0;
            computeDelayJitter(packetRecords.at(nodeId), d, j);
            delayMs  = d * 1000.0;
            jitterMs = j * 1000.0;
        }
        energyPerPacket = (tx > 0) ? consumedEnergy / (double)tx : 0.0;
    }
    else if (tech == "WiFi")
    {
    
        double delaySum   = 0.0;
        double jitterSum  = 0.0;
        uint32_t rxCount  = 0;
        uint32_t jitterCount = 0;
    
         if (wifiFlowMonitor != nullptr && wifiFlowClassifier != nullptr)
        {
            for (auto &flow : wifiFlowMonitor->GetFlowStats())
            {
                Ipv4FlowClassifier::FiveTuple t =
                    wifiFlowClassifier->FindFlow(flow.first);
        
                auto itSrc = ipToNodeInterface.find(t.sourceAddress);
                if (itSrc == ipToNodeInterface.end()
                    || itSrc->second.nodeId != nodeId
                    || itSrc->second.tech   != "WiFi") continue;
        
                tx += flow.second.txPackets;
                rx += flow.second.rxPackets;
        
                if (flow.second.rxPackets > 0)
                {
                    delaySum += flow.second.delaySum.GetSeconds();
                    rxCount  += flow.second.rxPackets;
                }
                if (flow.second.rxPackets > 1)
                {
                    jitterSum   += flow.second.jitterSum.GetSeconds();
                    jitterCount += (flow.second.rxPackets - 1);
                }
            }
        }
    
        pdr      = (tx > 0)         ? (double)rx / tx * 100.0         : 0.0;
        delayMs  = (rxCount > 0)    ? (delaySum  / rxCount)  * 1000.0 : 0.0;
        jitterMs = (jitterCount > 0)? (jitterSum / jitterCount) * 1000.0 : 0.0;
    
        wifiStatsMap[nodeId].txPackets  = tx;
        wifiStatsMap[nodeId].rxPackets  = rx;
        wifiStatsMap[nodeId].pdr        = pdr;
        wifiStatsMap[nodeId].avgDelay   = delayMs;
        wifiStatsMap[nodeId].jitter     = jitterMs;
    
        energyPerPacket = (tx > 0) ? consumedEnergy / (double)tx : 0.0;
    }  
    else if (tech == "SigFox")
    {
        tx = sigfoxPacketsSent.count(nodeId)   ? sigfoxPacketsSent[nodeId] : 0;
        rx = sigfoxPacketsReceived.count(nodeId) ? sigfoxPacketsReceived[nodeId] : 0;
        pdr = (tx > 0) ? (double)rx / tx * 100.0 : 0.0;

        if (sigfoxPacketRecords.count(nodeId))
        {
            double d = 0.0, j = 0.0;
            computeDelayJitter(sigfoxPacketRecords.at(nodeId), d, j);
            delayMs  = d * 1000.0;
            jitterMs = j * 1000.0;
        }
        energyPerPacket = (tx > 0) ? consumedEnergy / (double)tx : 0.0;
    }

    /* ================= Charge réseau ================= */
    uint32_t wifiActive = 0, loraActive = 0, sigfoxActive = 0;
    if (nodeNetworkLoadAtActivation.count(nodeId))
    {
        wifiActive   = nodeNetworkLoadAtActivation[nodeId]["WiFi"];
        loraActive   = nodeNetworkLoadAtActivation[nodeId]["LoRa"];
        sigfoxActive = nodeNetworkLoadAtActivation[nodeId]["SigFox"];
    }

    /* ================= MODIFICATION : Écriture CSV ================= */
    std::ofstream csvFile("randomappend501.csv", std::ios::app);
    csvFile << nodeId          << ","
            << activationTime  << ","
            << stopTime        << ","
            << tech            << ","
            << app             << ","
            << wifiActive      << ","
            << loraActive      << ","
            << sigfoxActive    << ","
            << nodeSpeed       << ","
            << std::fixed << std::setprecision(2)
            << distWiFi        << ","  // Remplacé nodeDist par distWiFi
            << distLoRa        << ","  // Ajout de la distance LoRa
            << distSigFox      << ","  // Ajout de la distance SigFox
            << tx              << ","
            << rx              << ","
            << pdr             << ","
            << delayMs         << ","
            << jitterMs        << ","
            << initE           << ","
            << initialPct      << ","
            << remainingEnergy << ","
            << remainingPct    << ","
            << consumedEnergy  << ","
            << energyPerPacket << "\n";

    // Marquer ce nœud comme déjà écrit
    nodesAlreadyWrittenToCSV.insert(nodeId);

    // Libérer la mémoire
    nodeTrajectory.erase(nodeId);

    csvFile.flush();
    csvFile.close();

    NS_LOG_UNCOND("[CSV] Row appended for Node " << nodeId << " | Tech: " << tech 
                  << " | Distances: WiFi=" << distWiFi << "m, LoRa=" << distLoRa << "m, SigFox=" << distSigFox << "m");
}



void WriteNodeSummaryCsv(const std::string &filename)
{
    std::ofstream csvFile(filename);
    if (!csvFile.is_open()) {
        NS_LOG_UNCOND("[ERROR] Impossible de créer le fichier summary.");
        return;
    }

    
    csvFile << "NodeId,ActivationTime,StoppedTime,Tech,WiFiActive,LoRaActive,SigFoxActive,"
            << "App,Speed(m/s),DistanceToWiFi(m),DistanceToLoRa(m),DistanceToSigFox(m),"
            << "TxPackets,RxPackets,PDR(%),AvgDelay(ms),Jitter(ms),"
            << "InitialEnergy(J),InitialBattery(%),"
            << "RemainingEnergy(J),RemainingBattery(%),"
            << "ConsumedEnergy(J),EnergyPerPacket(J)\n";

    // Lambda interne pour calculer Delay et Jitter à partir des vecteurs de records
    auto computeDelayJitter = [](const std::vector<PacketRecord>& records, double& outDelay, double& outJitter)
    {
        std::vector<double> delays;
        for (const auto& r : records)
            if (r.received) delays.push_back(r.delay);

        if (delays.empty()) { outDelay = 0.0; outJitter = 0.0; return; }

        double sum = 0.0;
        for (double d : delays) sum += d;
        outDelay = sum / delays.size();

        if (delays.size() > 1) {
            double jsum = 0.0;
            for (size_t i = 1; i < delays.size(); ++i)
                jsum += std::abs(delays[i] - delays[i - 1]);
            outJitter = jsum / (delays.size() - 1);
        } else outJitter = 0.0;
    };

    for (auto &entry : nodeEnergyMap)
    {
        uint32_t nodeId = entry.first;

        /* ================= Énergie ================= */
        double initE           = nodeInitialEnergy.count(nodeId) ? nodeInitialEnergy[nodeId] : maxCapacity;
        double remainingEnergy = nodeEnergyMap[nodeId].remainingEnergy;
        double consumedEnergy  = nodeEnergyMap[nodeId].consumedEnergy;

        double initialPct   = (initE / maxCapacity) * 100.0;
        double remainingPct = (remainingEnergy / maxCapacity) * 100.0;

        /* ================= Tech / App / Infos ================= */
        std::string tech = nodeTechMap.count(nodeId) ? nodeTechMap[nodeId] : "Unknown";
        std::string app  = nodeAppMap.count(nodeId)  ? nodeAppMap[nodeId]  : "Unknown";

        double activationTime = nodeActivationTime.count(nodeId) ? nodeActivationTime[nodeId] : 0.0;
        double stopTime       = nodeStopTime.count(nodeId)       ? nodeStopTime[nodeId]       : TotalTime; // Fallback temps max
       
        double distWiFi   = 0.0;
        double distLoRa   = 0.0;
        double distSigFox = 0.0;
    
        if (nodeDistanceToAP.count(nodeId))
        {
            distWiFi   = nodeDistanceToAP[nodeId].count("WiFi")   ? nodeDistanceToAP[nodeId]["WiFi"]   : 0.0;
            distLoRa   = nodeDistanceToAP[nodeId].count("LoRa")   ? nodeDistanceToAP[nodeId]["LoRa"]   : 0.0;
            distSigFox = nodeDistanceToAP[nodeId].count("SigFox") ? nodeDistanceToAP[nodeId]["SigFox"] : 0.0;
        }
        double nodeSpeed      = nodeSpeedMap.count(nodeId)       ? nodeSpeedMap[nodeId]       : 0.0;

        /* ================= Stats réseau dynamiques à la source ================= */
        uint32_t tx = 0, rx = 0;
        double pdr = 0.0, delayMs = 0.0, jitterMs = 0.0;
        double energyPerPacket = 0.0;

        if (tech == "LoRa")
        {
            tx = nodeEnergyMap[nodeId].packetsSent;
            rx = packetsReceivedPerNodeAtNetworkServer.count(nodeId) ? packetsReceivedPerNodeAtNetworkServer[nodeId] : 0;
            pdr = (tx > 0) ? (double)rx / tx * 100.0 : 0.0;

            if (packetRecords.count(nodeId)) {
                double d = 0.0, j = 0.0;
                computeDelayJitter(packetRecords.at(nodeId), d, j);
                delayMs  = d * 1000.0;
                jitterMs = j * 1000.0;
            }
            energyPerPacket = (tx > 0) ? consumedEnergy / (double)tx : 0.0;
        }
        else if (tech == "WiFi")
        {
            if (wifiFlowMonitor) {
                wifiFlowMonitor->CheckForLostPackets();
                double delaySum = 0.0, jitterSum = 0.0;
                uint32_t rxCount = 0, jitterCount = 0;

                for (auto &flow : wifiFlowMonitor->GetFlowStats()) {
                    Ipv4FlowClassifier::FiveTuple t = wifiFlowClassifier->FindFlow(flow.first);
                    auto itSrc = ipToNodeInterface.find(t.sourceAddress);
                    if (itSrc == ipToNodeInterface.end() || itSrc->second.nodeId != nodeId || itSrc->second.tech != "WiFi") 
                        continue;

                    tx += flow.second.txPackets;
                    rx += flow.second.rxPackets;

                    if (flow.second.rxPackets > 0) {
                        delaySum += flow.second.delaySum.GetSeconds();
                        rxCount  += flow.second.rxPackets;
                    }
                    if (flow.second.rxPackets > 1) {
                        jitterSum   += flow.second.jitterSum.GetSeconds();
                        jitterCount += (flow.second.rxPackets - 1);
                    }
                }
                pdr      = (tx > 0)          ? (double)rx / tx * 100.0         : 0.0;
                delayMs  = (rxCount > 0)     ? (delaySum  / rxCount)  * 1000.0 : 0.0;
                jitterMs = (jitterCount > 0) ? (jitterSum / jitterCount) * 1000.0 : 0.0;
            }
            energyPerPacket = (tx > 0) ? consumedEnergy / (double)tx : 0.0;
        }
        else if (tech == "SigFox")
        {
            tx = sigfoxPacketsSent.count(nodeId)      ? sigfoxPacketsSent[nodeId]      : 0;
            rx = sigfoxPacketsReceived.count(nodeId)  ? sigfoxPacketsReceived[nodeId]  : 0;
            pdr = (tx > 0) ? (double)rx / tx * 100.0 : 0.0;

            if (sigfoxPacketRecords.count(nodeId)) {
                double d = 0.0, j = 0.0;
                computeDelayJitter(sigfoxPacketRecords.at(nodeId), d, j);
                delayMs  = d * 1000.0;
                jitterMs = j * 1000.0;
            }
            energyPerPacket = (tx > 0) ? consumedEnergy / (double)tx : 0.0;
        }

        /* ================= Charge réseau ================= */
        uint32_t wifiActive = 0, loraActive = 0, sigfoxActive = 0;
        if (nodeNetworkLoadAtActivation.count(nodeId))
        {
            wifiActive   = nodeNetworkLoadAtActivation[nodeId]["WiFi"];
            loraActive   = nodeNetworkLoadAtActivation[nodeId]["LoRa"];
            sigfoxActive = nodeNetworkLoadAtActivation[nodeId]["SigFox"];
        }

        /* ================= Écriture CSV ================= */
        // ✅ DOUBLE CHECKÉ : L'ordre ici correspond au millimètre près aux colonnes du Header
        csvFile << nodeId           << ","
                << activationTime  << ","
                << stopTime        << ","
                << tech            << ","
                << wifiActive      << ","
                << loraActive      << ","
                << sigfoxActive    << ","
                << app             << ","
                << nodeSpeed       << ",";
                
        // Passage en précision fixe pour les mesures de distance et métriques
        csvFile << std::fixed << std::setprecision(2)
                << distWiFi        << ","
                << distLoRa        << ","
                << distSigFox      << ","
                << tx              << ","
                << rx              << ","
                << pdr             << ","
                << delayMs         << ","
                << jitterMs        << ","
                << initE           << ","
                << initialPct      << ","
                << remainingEnergy << ","
                << remainingPct    << ","
                << consumedEnergy  << ","
                << energyPerPacket << "\n";
    }

    csvFile.close();
    NS_LOG_UNCOND("[CSV] Summary écrit avec succès : " << filename);
}




struct WaveEvent { double t; uint32_t size; };

// Planning NHPP compose : N_end noeuds repartis en 3 phases.
// Arrivees sur [tStart, T - 60 s] pour que chaque noeud vive >= 60 s.
std::vector<WaveEvent> BuildWaveSchedule(double T, uint32_t nToPlace,
                                         uint32_t N, double tStart)
{
    Ptr<UniformRandomVariable> u = CreateObject<UniformRandomVariable>();
    const double tEnd = T - 60.0;

    // Frontieres des phases (0.30 T et 0.75 T), bornees a [tStart, tEnd]
    double e1 = std::min(std::max(0.30 * T, tStart), tEnd);
    double e2 = std::min(std::max(0.75 * T, e1), tEnd);
    const double edge[4] = {tStart, e1, e2, tEnd};

    // Taille max de vague par phase (comme avant)
    const uint32_t maxB[3] = {
        std::max<uint32_t>(2, (uint32_t)(0.03 * N)),
        std::max<uint32_t>(3, (uint32_t)(0.06 * N)),
        std::max<uint32_t>(2, (uint32_t)(0.03 * N))};

    // Intensites relatives (lambda_i en vagues/s, a une constante pres)
    const double w[3] = {1.0 / 0.015, 1.0 / 0.007, 1.0 / 0.012};

    // p_i proportionnel a lambda_i * |I_i| * E[Y_i]
    double mass[3], tot = 0.0;
    for (int p = 0; p < 3; ++p) {
        double len = std::max(0.0, edge[p + 1] - edge[p]);
        mass[p] = w[p] * len * (1.0 + maxB[p]) / 2.0;
        tot += mass[p];
    }

    // Quotas par phase (multinomiale) : total exact = nToPlace
    uint32_t quota[3] = {0, 0, 0};
    for (uint32_t i = 0; i < nToPlace; ++i) {
        double r = u->GetValue(0.0, tot);
        int p = (r < mass[0]) ? 0 : (r < mass[0] + mass[1] ? 1 : 2);
        if (edge[p + 1] - edge[p] <= 0.0) p = 1;
        quota[p]++;
    }

    std::vector<WaveEvent> ev;
    for (int p = 0; p < 3; ++p) {
        uint32_t left = quota[p];
        std::vector<uint32_t> sizes;
        while (left > 0) {
            uint32_t y = u->GetInteger(1, std::min(maxB[p], left));
            sizes.push_back(y);
            left -= y;
        }
        std::vector<double> times;
        for (size_t k = 0; k < sizes.size(); ++k)
            times.push_back(u->GetValue(edge[p], edge[p + 1]));
        std::sort(times.begin(), times.end());
        for (size_t k = 0; k < sizes.size(); ++k)
            ev.push_back({times[k], sizes[k]});
    }
    std::sort(ev.begin(), ev.end(),
              [](const WaveEvent& a, const WaveEvent& b){ return a.t < b.t; });
    return ev;
}void ScheduleOneWave(
    NodeContainer waveNodes,
    NetDeviceContainer wifiDevices,
    NetDeviceContainer loraDevices,
    NetDeviceContainer sigfoxDevices,
    EnergySourceContainer energySources,
    Ipv4Address wifiServerAddr,
    Time simulationEnd,
    uint32_t nodesPerWave,
    Time waveInterval,        // conserve pour compatibilite, non utilise
    uint32_t nextNodeIndex)
{
    // Le planning est fixe a t = 0 (BuildWaveSchedule) : aucune replanification ici.
    // Le dernier noeud de waveNodes est le serveur : il n'est jamais active.
    const uint32_t lastEnd = waveNodes.GetN() - 1;   // indice exclu (serveur)

    for (uint32_t k = 0; k < nodesPerWave && nextNodeIndex < lastEnd; ++k)
    {
        Ptr<Node> node  = waveNodes.Get(nextNodeIndex);
        uint32_t nodeId = node->GetId();

        if (mobilityInstalled[nodeId]) { nextNodeIndex++; continue; }

        // ---------------- Application ----------------
        AppConfig   appConfig = SelectRandomApplication();
        std::string appName   = GetAppName(appConfig.type);

        uint32_t appId = 0;
        if      (appName == "HVAC")                     appId = 0;
        else if (appName == "LIGHT")                    appId = 1;
        else if (appName == "EMERGENCY")                appId = 2;
        else if (appName == "SURVEILLANCE")             appId = 3;
        else if (appName == "VOIP")                     appId = 4;
        else if (appName == "VR" || appName == "VR/AR") appId = 5;

        Time activationTime = Simulator::Now();

        Time applicationDuration = Seconds(200.0);
        if      (appName == "HVAC")                     applicationDuration = Seconds(hvacDuration);
        else if (appName == "LIGHT")                    applicationDuration = Seconds(lightDuration);
        else if (appName == "EMERGENCY")                applicationDuration = Seconds(emergencyDuration);
        else if (appName == "SURVEILLANCE")             applicationDuration = Seconds(surveillanceDuration);
        else if (appName == "VR" || appName == "VR/AR") applicationDuration = Seconds(vrarDuration);
        else if (appName == "VOIP")                     applicationDuration = Seconds(voipDuration);

        Time waveStopTime = activationTime + applicationDuration;
        if (waveStopTime > simulationEnd) waveStopTime = simulationEnd;

        // ---------------- Mobilite ----------------
        SetMobilityBasedOnApp(node, appConfig.type);
        mobilityInstalled[nodeId] = true;

        Ptr<MobilityModel> mob = node->GetObject<MobilityModel>();
        if (mob)
        {
            mob->TraceConnectWithoutContext("CourseChange",
                MakeBoundCallback(&OnCourseChangeDirect, nodeId));
        }

        // Vitesse initiale reelle (ConstantPosition -> GetVelocity() = 0, on lit l'etat manuel)
        double realSpeed = 0.0;
        if (appName != "HVAC" && appName != "LIGHT" && appName != "SURVEILLANCE")
        {
            auto it = manualMobilityState.find(nodeId);
            if (it != manualMobilityState.end())
            {
                const Vector& v = it->second.velocity;
                realSpeed = std::sqrt(v.x * v.x + v.y * v.y);
            }
        }
        nodeSpeedMap[nodeId] = realSpeed;

        // Distances aux passerelles
        nodeDistanceToAP[nodeId] = GetDistancesToAll(node);

        // ---------------- Energie ----------------
        if (nodeId >= energySources.GetN())
        {
            NS_LOG_UNCOND("[ERROR] NodeId " << nodeId << " hors de energySources");
            nextNodeIndex++;
            continue;
        }

        Ptr<energy::LiIonEnergySource> source =
            DynamicCast<energy::LiIonEnergySource>(energySources.Get(nodeId));

        if (source == nullptr)
        {
            NS_LOG_UNCOND("[WARNING] Source d'energie introuvable pour le Node " << nodeId);
            nodeInitialEnergy[nodeId] = 26640.0;
        }
        else
        {
            nodeInitialEnergy[nodeId] = source->GetRemainingEnergy();
        }

        // ---------------- Technologie (uniforme sur 3 : WiFi / LoRa / SigFox, ~33 % chacune) ----------------
        int techChoice = (int)(techSelector->GetValue());
        if (techChoice > 2) techChoice = 2;   
        std::string techName;
        switch (techChoice) {
            case 0:  techName = "WiFi";   break;
            case 1:  techName = "LoRa";   break;
            default: techName = "SigFox"; break;
        }

        // ---------------- Enregistrements (charge AVANT activation) ----------------
        nodeActivationTime[nodeId]                    = activationTime.GetSeconds();
        nodeNetworkLoadAtActivation[nodeId]["WiFi"]   = activeNodesPerTech["WiFi"];
        nodeNetworkLoadAtActivation[nodeId]["LoRa"]   = activeNodesPerTech["LoRa"];
        nodeNetworkLoadAtActivation[nodeId]["SigFox"] = activeNodesPerTech["SigFox"];

        activeNodesPerTech[techName]++;

        nodeTechMap[nodeId]   = techName;
        nodeTechIdMap[nodeId] = techChoice;
        nodeAppMap[nodeId]    = appName;
        nodeAppIdMap[nodeId]  = appId;

        if (source != nullptr)
        {
            if (energyTraceConnected.insert(nodeId).second)
            {
                source->TraceConnectWithoutContext("RemainingEnergy",
                    MakeBoundCallback(&OnRemainingEnergy, nodeId, techName));
                source->TraceConnectWithoutContext("TotalEnergyConsumption",
                    MakeBoundCallback(&OnTotalEnergyConsumption, nodeId, techName));
            }

            if (techChoice == 0 && nodeId < wifiDevices.GetN())
                wifiRadioEnergyHelper.Install(wifiDevices.Get(nodeId), source);
            else if (techChoice == 1 && nodeId < loraDevices.GetN())
                LoraradioEnergyHelper.Install(loraDevices.Get(nodeId), source);
            else if (techChoice == 2 && nodeId < sigfoxDevices.GetN())
                sigfoxRadioEnergyHelper.Install(sigfoxDevices.Get(nodeId), source);
        }

        // ---------------- Lancement de l'application ----------------
        NodeContainer singleNode;
        singleNode.Add(node);

        Time relativeStart    = Seconds(0.0);
        Time relativeDuration = waveStopTime - Simulator::Now();
        Time stopCbDelay = relativeDuration + Seconds(1.0);
        Time maxCbDelay  = simulationEnd - Simulator::Now() - MilliSeconds(10);
        if (stopCbDelay > maxCbDelay) stopCbDelay = maxCbDelay;

        if (techChoice == 0) // WiFi
        {
            ApplicationContainer app = CreateUdpClient(singleNode, wifiServerAddr,
                appConfig.port, appConfig.packetSize, appConfig.period,
                relativeStart, relativeDuration);
            app.Start(relativeStart);
            app.Stop(relativeDuration);
            Simulator::Schedule(stopCbDelay, &OnAppStop, nodeId, techName);
            clientApps.Add(app);
            globalAllApps.Add(app);
            Ptr<UdpClient> client = DynamicCast<UdpClient>(app.Get(0));
            if (client)
                client->TraceConnectWithoutContext("Tx", MakeBoundCallback(&OnWifiPacketTxApp, nodeId));
        }
        else if (techChoice == 1) // LoRa
        {
            ApplicationContainer appContainer = CreatePeriodicApp(singleNode,
                appConfig.period, appConfig.packetSize, relativeStart, relativeDuration);
            appContainer.Start(relativeStart);
            appContainer.Stop(relativeDuration);
            Simulator::Schedule(stopCbDelay, &OnAppStop, nodeId, techName);
            globalAllApps.Add(appContainer);
            Ptr<PeriodicSender> sender = DynamicCast<PeriodicSender>(appContainer.Get(0));
            if (sender)
                sender->TraceConnectWithoutContext("Tx", MakeBoundCallback(&OnPacketTxLora, nodeId));
        }
        else // Sigfox
        {
            ApplicationContainer appContainer = CreatePeriodicsigfoxApp(singleNode,
                appConfig.period, appConfig.packetSize, relativeStart, relativeDuration);
            appContainer.Start(relativeStart);
            appContainer.Stop(relativeDuration);
            Simulator::Schedule(stopCbDelay, &OnAppStop, nodeId, techName);
            globalAllApps.Add(appContainer);
            Ptr<SigFoxPeriodicSender> sender = DynamicCast<SigFoxPeriodicSender>(appContainer.Get(0));
            if (sender)
                sender->TraceConnectWithoutContext("Tx", MakeBoundCallback(&OnPacketsigfoxTx, nodeId));
        }

        nextNodeIndex++;
    }
}
