#include <xc.h>
#include "pragma.h"
#include <stdio.h>
#define _XTAL_FREQ 10000000
#define FPWM                30000
#define TIMER2_PRESC        1
#define BAUD_RATE       9600


char car;


// Initialisation des périphériques
void init_periph(void){
    TRISAbits.RA0 = 1; //init capteur IR en entrée
    TRISAbits.RA1 = 1; //init capteur IR en entrée
    TRISAbits.RA2 = 1; //init capteur IR en entrée
    TRISAbits.RA3 = 1; //init capteur IR en entrée
    TRISAbits.RA4 = 1; //init capteur IR en entrée
    TRISCbits.RC0 = 0; //sens moteur gauche en sortie
    TRISCbits.RC5 = 0; //sens moteur droit en sortie
    
    TRISCbits.RC1 = 0; //sens moteur gauche en sortie
    TRISCbits.RC2 = 0; //sens moteur droit en sortie
    
    LATCbits.LATC0 = 1; //sens moteur gauche : en avant
    LATCbits.LATC1 = 1; //Moteur gauche activé
    LATCbits.LATC5 = 0; //sens moteur droit : en avant
    LATCbits.LATC2 = 1; //Moteur droit activé
    TRISDbits.RD5 = 1; //init capteur avant TOR
    TRISDbits.RD6 = 1; //init capteur avant TOR
}


// Initialisation de l'ADC
void init_adc(void) {

    ADCON2bits.ADFM = 1; // justification à droite.
    ADCON1bits.VCFG0 = 0; // référence VDD
    ADCON1bits.VCFG1 = 0; // référence VSS
    ADCON1bits.PCFG = 0b1010;
    ADCON2bits.ADCS = 0b101; // Fosc/16.
    ADCON2bits.ACQT = 0b001; // 2Tad  4
    ADCON0bits.ADON = 1; // ADC enabled.
}


/**
 * Initialisation du PWM utilis� pour faire varier la vitesse des moteurs
 */
void init_pwm(void) {
    CCP1CONbits.CCP1M = 0b1100; //Configuration en mode PWM
    CCP2CONbits.CCP2M = 0b1100; //Configuration en mode PWM
}



void init_timer2(unsigned char PR2_value) {
    T2CONbits.TOUTPS = 0b000; //postscaler = 1:1
    T2CONbits.T2CKPS = 0b00; //precaler à 1:1

    PR2 = PR2_value;

    T2CONbits.TMR2ON = 1; // Timer2 ON
}


unsigned int* read_adc(void) {
    int val[5];
    for (int i = 0; i < 5; i++) {
        __delay_us(20);
        ADCON0bits.CHS = i; // AN0 selectionné.
        ADCON0bits.GO = 1; //démarre la conversion.
        while (ADCON0bits.GO != 0); // Attente fin de conversion.
        val[i] = ((unsigned int) ADRESH << 8) + (unsigned int) ADRESL; //val prend les 8 bits de poids fort de la conversion
    }
    return val;
}
//Fonctions de gestion de la vitesse et du sens de chaque moteur

void vitesse_d(int v) {
    if (v < 0) {
        PORTCbits.RC5 = 0; // sens recul
        v = -v;
    } else
        PORTCbits.RC5 = 1; //sens avance
    CCP1CONbits.CCP1X = (unsigned) ((v & 0x0002) != 0); // Affectation du Bit5 de CCP1CON
    CCP1CONbits.CCP1Y = (unsigned) ((v & 0x0001) != 0); // Affectation du Bit4 de CCP1CON
    CCPR1L = (unsigned char) (v >> 2); // Affectation de CCPR1L.
}

void vitesse_g(int v) {
    if (v < 0) {
        PORTCbits.RC0 = 0; //reculer
        v = -v;
    } else
        PORTCbits.RC0 = 1; //avancer
    CCP2CONbits.CCP2X = (unsigned) ((v & 0x0002) != 0); // Affectation du Bit5 de CCP2CON
    CCP2CONbits.CCP2Y = (unsigned) ((v & 0x0001) != 0); // Affectation du Bit4 de CCP2CON
    CCPR2L = (unsigned char) (v >> 2); // Affectation de CCPR2L.
}

//Fontions renvoyant l'état des capteurs IR TOR

int detection_obstacle() {
    return PORTDbits.RD5 == 0 && PORTDbits.RD6 == 0;
}

 
int obstacle_g() {
    return PORTDbits.RD5 == 0 && PORTDbits.RD6 == 1;
}


int obstacle_d() {
    return PORTDbits.RD5 == 1 && PORTDbits.RD6 == 0;
}

void init_LS(void)
 {
    TRISCbits.TRISC6 = 0; //Output (Tx)
    TRISCbits.TRISC7 = 1; //Input (Rx)
 
    TXSTAbits.TX9 =0; //8bits 
    TXSTAbits.SYNC =0; //Mode asynchrone
    TXSTAbits.BRGH =1; //High speed
    TXSTAbits.TXEN =1; //Transmit enabled

    RCSTAbits.RX9 =0; //8bits
    RCSTAbits.SPEN = 1; //Serial port enabled
    RCSTAbits.CREN = 1; //Continuous receive enabled
    
    SPBRG = (unsigned char)(-1 + (float)_XTAL_FREQ/(16.0*(float)BAUD_RATE));
    
   // Gestion de la communication radio
    TRISBbits.RB3 = 0;
    TRISBbits.RB4 = 1; //RB4 en entr�e
    TRISBbits.RB5 = 0; //Pr�paration de la communication radio
    PORTBbits.RB3 = 1;
    PORTBbits.RB5 = 0; //Initialisation  � 0 (le PIC est pr�t)
    __delay_ms(1000);
 }

void putch( char c)
 {
   while(PIR1bits.TXIF == 0);// Si Transmit full attendre ?
   while(PORTBbits.RB4 == 1); //Smartalpha pr�t ?
   TXREG = c;
 }


char getch(void)
 {

    while(PIR1bits.RCIF == 0);
    
    return RCREG;
 }




void mode_suiveur() {
    //Nous avons choisi de réaliser une boucle dans la fonction mode_suiveur() pour simplifier son appel dans main()
    while(1){
    int couleur_frontiere = 200; //Couleur seuil entre la ligne et l'extérieur
    
    //Tableau où l'on va récupérer les valeurs de l'adc des capteurs de ligne
    
    int adcValue[5];
    int *p = read_adc();
    adcValue[0] = *(p + 0);
    adcValue[1] = *(p + 1);
    adcValue[2] = *(p + 2);
    adcValue[3] = *(p + 3);
    adcValue[4] = *(p + 4);
    
    
    //empêche le débordement à gauche
    if ((adcValue[0] > couleur_frontiere )) {
        vitesse_d(333);//333 est une valeur calculée à partir de la formule du calcul du duty cycle. 333 maximise le duty cycle
        vitesse_g(-333);
    } 
    
    //empêche le débordement à droite par un pivot
    else if ((adcValue[4] > couleur_frontiere )) {
        vitesse_d(-333);
        vitesse_g(333);
    } 
    //empêche le débordement à gauche par un pivot
    else if ((adcValue[2] > couleur_frontiere )) {
        vitesse_d(333);
        vitesse_g(333);
    } 
    //correction à droite en arc de cercle
    else if ((adcValue[3] > couleur_frontiere )) {
        vitesse_g(300);
        vitesse_d(100);
    }
     //correction à gauche en arc de cercle
    else if ((adcValue[1] > couleur_frontiere )) {
        vitesse_g(100);
        vitesse_d(300);
    }
    //gestion du demi-tour si tous les capteurs détectent du blanc
    else if ((adcValue[0]<couleur_frontiere)&(adcValue[1]<couleur_frontiere)&(adcValue[2]<couleur_frontiere)&(adcValue[3]<couleur_frontiere)&(adcValue[4]<couleur_frontiere)){
        vitesse_d(-333);
        vitesse_g(333);//sens de rotation arbitraire
    }
    
    
    }
}

void mode_combat(void){
     //Nous avons choisi de réaliser une boucle dans la fonction mode_combat() pour simplifier son appel dans main()
    while(1){
    //Tableau où l'on va récupérer les valeurs de l'adc des capteurs de ligne
     
    int adcValue[5];
    int *p = read_adc();
    adcValue[0] = *(p + 0);
    adcValue[1] = *(p + 1);
    adcValue[2] = *(p + 2);
    adcValue[3] = *(p + 3);
    adcValue[4] = *(p + 4);
    
    
    /*ATTAQUER*/ 
    
    // Attaque de face       
    if (detection_obstacle()){
        vitesse_g(333);
        vitesse_d(333);
        //printf("centre"); affichage de test des capteurs

    }
    
    //Attaque d'un adversaire à gauche
    else if (obstacle_g()){
        vitesse_g(100); //l�ger virage � gauche en d�s�quilibrant les vitesses de chaque roue
        vitesse_d(333); //l�ger virage � gauche en d�s�quilibrant les vitesses de chaque roue
        //printf("gauche"); affichage de test des capteurs
    }
    
    //Attaque d'un adversaire à gauche
    else if (obstacle_d()){
        vitesse_g(333); //l�ger virage � droite en d�s�quilibrant les vitesses de chaque roue
        vitesse_d(100); //l�ger virage � droite en d�s�quilibrant les vitesses de chaque roue
        //printf("droite"); afichage de test des capteurs
    }
    
    /*DETECTER LES BORDS DE L'ARENE*/
    
    int couleur_bord = 200;
    
    //Bord à gauche
    if ((adcValue[0] < couleur_bord )) {
        vitesse_d(-333);
        vitesse_g(333);
    }
    
    //Bord à droite
    if ((adcValue[4] < couleur_bord )) {
        vitesse_g(-333);
        vitesse_d(333);
    }

    }
}

void main(void) {
    TRISC = 0; //mise en sortie du TRISC pour éviter les courts-circuits 
    
    //Initialisations
    init_periph();
    init_adc();
    init_pwm();
    init_LS();
    //Initialisation des vitesses
    vitesse_g(0); 
    vitesse_d(0);
   
    //Initialisation du Timer2
    unsigned int PR2_value = ((float) _XTAL_FREQ / (4 * (float) FPWM * (float) TIMER2_PRESC)) - 1; //valeur du cours
    init_timer2(PR2_value); 
    printf("Robot PRET !\n\r"); //envoi de la ligne à afficher à putty

    while (1) {
        
       
        

    //mode_suiveur(); lancement test du mode suiveur de ligne
    //mode_combat(); lancement test du mode combat
        car  = getch();
        
            if (car == 's'){
                __delay_ms(50);
                printf("\n\r Mode Suiveur ON\n\r");
                mode_suiveur();
            }// activation du mode suiveur lorsque l'on appuie sur "s"
            else if (car == 'c'){
                __delay_ms(50);
                printf("\n\r Mode Combat ON\n\r");
                mode_combat();
                
            }// activation du mode combat lorsque l'on appuie sur "c"
    // Il faut appuyer sur le bouton Reset du robot pour changer de mode de jeu
    
    }
}
